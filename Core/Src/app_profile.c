/**
 ******************************************************************************
 * @file    app_profile.c
 * @brief   速度规划（梯形 / S 曲线）实现
 ******************************************************************************
 *
 * 三段曲线都在"归一化时间" x = elapsed/dur ∈ [0,1] 上计算，
 * 输出"归一化位移" y ∈ [0,1]，再乘以行程就是这一拍的角度。
 *
 *   STEP   : y = 0 (x<1) , y = 1 (x>=1)
 *            速度是一条竖线（理论上无穷大），所以会甩。只在测试/急停复位时用。
 *
 *   TRAP   : 加速段 1/4、匀速段 1/2、减速段 1/4
 *              加速(0<=x<0.25):  y = (8/3)·x²
 *              匀速(0.25<=x<0.75): y = 1/6 + (4/3)·(x-0.25)
 *              减速(0.75<=x<=1) :  y = 1 - (8/3)·(1-x)²
 *            峰值速度是平均速度的 4/3 倍 —— 这就是"梯形"名字的来源
 *            （速度-时间图上是一个梯形）。
 *
 *   SCURVE : y = 3x² - 2x³ （smoothstep）
 *            速度 vy = 6x(1-x)，是个抛物线，起点终点都是 0，中间最大 1.5 倍。
 *            加速度在起点最大、中间为 0 —— 所以起停最柔，最不容易甩。
 *
 * 为什么用 smoothstep 而不是标准的 5 次多项式：
 *   3x²-2x³ 只需要两次乘加，5 次要四次；在 200Hz 的节拍里差几微秒，
 *   而且 3x²-2x³ 的速度曲线已经是连续钟形，足够满足"角速度无跳变"。
 *
 ******************************************************************************
 */

#include "app_profile.h"

/* 把 0~1000 的千分值放大到 0~10000，中间运算保留两位有效精度，
 * 最后再缩回去。这样 (8/3)x² 这种分数不至于因为取整而失真。 */
#define PM_SCALE   10000u

/**
 * @brief 计算归一化时间 x，用 0~PM_SCALE 表示
 */
static uint32_t prof_time_x(uint32_t elapsed_ms, uint32_t dur_ms)
{
    uint32_t x;

    if (dur_ms == 0u)
    {
        return PM_SCALE;            /* 时长 0：当成已经走完 */
    }
    if (elapsed_ms >= dur_ms)
    {
        return PM_SCALE;
    }

    /* x = elapsed * PM_SCALE / dur，先乘后除避免整数除法丢精度 */
    x = (uint32_t)(((uint64_t)elapsed_ms * (uint64_t)PM_SCALE) / (uint64_t)dur_ms);
    return x;
}

/**
 * @brief 梯形速度曲线：输入 x(0~PM_SCALE)，输出 y(0~PM_SCALE)
 */
static uint32_t prof_trap_y(uint32_t x)
{
    const uint32_t quarter = PM_SCALE / 4u;        /* 2500 */
    const uint32_t three_q = (PM_SCALE * 3u) / 4u; /* 7500 */

    if (x < quarter)
    {
        /* y = (8/3) * (x/SCALE)^2 * SCALE
         *   = 8 * x * x / (3 * SCALE) */
        return (uint32_t)(((uint64_t)8u * x * x) / (3u * PM_SCALE));
    }
    if (x < three_q)
    {
        /* y = 1/6 + (4/3)*(x - 1/4)
         * 用千分比展开： (SCALE/6) + 4*(x - SCALE/4)/3 */
        uint32_t base = PM_SCALE / 6u;                     /* 1666 */
        uint32_t lin  = (uint32_t)(((uint64_t)4u * (x - quarter)) / 3u);
        return base + lin;
    }
    {
        /* 对称减速段： y = 1 - (8/3)*(1 - x)^2 */
        uint32_t r = PM_SCALE - x;
        uint32_t tail = (uint32_t)(((uint64_t)8u * r * r) / (3u * PM_SCALE));
        return PM_SCALE - tail;
    }
}

/**
 * @brief S 曲线：y = 3x² - 2x³
 */
static uint32_t prof_scurve_y(uint32_t x)
{
    /* 单位化：u = x/SCALE ∈[0,1]
     * y = 3u² - 2u³ = u²(3 - 2u)
     * 直接整数化：  y = x²*(3*SCALE - 2x) / SCALE²   */
    uint32_t u2 = (uint32_t)(((uint64_t)x * x) / PM_SCALE);          /* u² * SCALE */
    uint32_t t  = (uint32_t)((3u * PM_SCALE) - (2u * x));            /* (3-2u) * SCALE */

    return (uint32_t)(((uint64_t)u2 * t) / PM_SCALE);
}

uint16_t app_profile_pos_pm(uint8_t kind, uint32_t elapsed_ms, uint32_t dur_ms)
{
    uint32_t y;

    /* 阶跃：没有中间过程 */
    if ((kind == (uint8_t)APP_PROFILE_STEP) || (dur_ms == 0u))
    {
        return (elapsed_ms >= dur_ms) ? (uint16_t)APP_PROFILE_FULL : 0u;
    }

    if (elapsed_ms >= dur_ms)
    {
        return (uint16_t)APP_PROFILE_FULL;      /* 走完就精确落在 1000，不留尾巴 */
    }

    switch (kind)
    {
    case (uint8_t)APP_PROFILE_TRAP:
        y = prof_trap_y(prof_time_x(elapsed_ms, dur_ms));
        break;

    case (uint8_t)APP_PROFILE_SCURVE:
        y = prof_scurve_y(prof_time_x(elapsed_ms, dur_ms));
        break;

    default:
        /* 协议里出现未知 profile：按最柔的 S 曲线处理，反正不会甩 */
        y = prof_scurve_y(prof_time_x(elapsed_ms, dur_ms));
        break;
    }

    /* PM_SCALE → 1000 千分比，四舍五入 */
    return (uint16_t)((y * APP_PROFILE_FULL + (PM_SCALE / 2u)) / PM_SCALE);
}

int16_t app_profile_lerp(int16_t start_d01, int16_t tgt_d01, uint16_t pm)
{
    int32_t span = (int32_t)tgt_d01 - (int32_t)start_d01;

    if (pm == 0u)
    {
        return start_d01;
    }
    if (pm >= APP_PROFILE_FULL)
    {
        return tgt_d01;             /* 端点直接返回目标，避免取整留下 1 个单位的偏差 */
    }

    /* 注意这里**故意不做四舍五入**，而是向起点方向截断：
     * 如果四舍五入，行程小的轴（比如夹爪只有 5°、span=50）在 pm=990 时
     * 50*990/1000 = 49.5，带 +500 的写法会算成 50 —— 提前一拍"到位"，
     * 于是四轴到位时刻出现几十毫秒的差（实测 47.9ms），T2 判据会被误判。
     * 截断后只会在最后 pm>=1000 那一拍才等于目标，四轴严格同一拍到位；
     * 代价是运动途中最多落后 1 个 LSB（0.1°），可忽略。 */
    return (int16_t)((int32_t)start_d01 +
                     (span * (int32_t)pm) / (int32_t)APP_PROFILE_FULL);
}
