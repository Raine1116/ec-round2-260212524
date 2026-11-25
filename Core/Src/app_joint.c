/**
  ******************************************************************************
  * @file    app_joint.c
  * @brief   关节标定参数与「角度 <-> 脉宽」映射（T1 / T3）
  ******************************************************************************
  */
#include "app_joint.h"

/* --------------------------------------------------------------------------
 *  标定表 —— 每一行都是 2026-11-25 在实机上按 50us 步进点动测出来的
 *
 *  怎么测的（答辩要能复现）：
 *    1. 上电，四路先输出零位，机械臂停在零位；
 *    2. 每次 ±50us 点动，一直走到「再走就顶住」为止；
 *    3. 「顶住」的判据：耳朵听到嗡嗡声（舵机在堵转）或咔咔声（塑料齿在跳齿），
 *       看到机构明显不动了，就立刻往回退 1~2 档（50~100us）；
 *    4. 把退回来的那个值记成 pulse_min_us / pulse_max_us。
 *
 *  为什么每个关节都要留余量（而不是走到刚刚不响的那个值）：
 *    舵机不是步进电机，堵转时电流会冲到 1A 以上，塑料齿几分钟就磨平。
 *    两边各留 50us（约 4.5°）是「既不牺牲可用角度、又不让舵机撞墙」的折中。
 *
 *  ├─ J1 底座 1100~2350  ：实测 1050/2400 顶住，各留 50us
 *  ├─ J2 肩   650~1300   ：实测 600/1350 顶住，各留 50us
 *  ├─ J3 肘   550~2450   ：实测 500/2500 顶住，各留 50us
 *  └─ J4 夹爪 1470~1580  ：实测 1450/1600 顶住，各留 20us
 *
 *  ★ 零位一律取「安全行程的中点」：
 *    这样张开、合拢（或上抬、下压）两个方向留的余量一样多，不会出现
 *    "往一边能走 90 度、往另一边 5 度就顶死"的情况。上电停在中间，
 *    后面做插补时两个方向的加速度也对称。
 *
 *  ★ 关节限位和别的关节的姿态有关（耦合）：
 *    J2 肩能抬多高，取决于 J3 肘当时折没折；这里记的是「零位姿态下」
 *    测出来的值，是偏保守的一组。夹取/举高动作如果发现某一轴提前顶住，
 *    说明当时姿态让它先撞了结构，不是标定错了。
 *
 *  ★ J4 夹爪为什么行程只有 110us（约 10°）：
 *    夹爪不是"连续转动的关节"，它只有开、合两个状态，机械结构本身的可动角
 *    就只有 150us（1600 全开 ~ 1450 全合）。留边的比例也不能照抄其它轴：
 *    总共才 150us，再各留 50us 就只剩三分之一能用了，所以按 20us 留。
 *    零位取 1525us（正中间），上电时夹爪是半开 —— 张开、合拢两边都有余量，
 *    这也是 11/25 那次"上电就顶到最大、一直滋滋"之后改的。
 *
 *  ★ 关于 J2 的零位 1125（不是 1500）：
 *    装摇臂的时候舵机没有先转到中位，摇臂是「随便停在哪个角度」压上去的，
 *    所以 1500us 对它来说已经接近行程上端（测出来 1500 时只到 +13.5°）。
 *    正确的做法是拆下来重新对中位，但拆装一次要半小时而且容易损坏木板。
 *    这里改用「软件零位」：把 550~1700 的中点 1125us 定义成这一轴的 0°。
 *    真实机械臂也都有 offset —— 零位本来就该由标定给出，而不是相信舵机出厂值。
 *
 *  ★ angle_min_d01 / angle_max_d01 是怎么来的：
 *    SG90 的 0.09 度/us（180° 对应 2000us）。为了让「0° 恰好落在零位上」，
 *    上下两侧分别按各自那一段脉宽换算：
 *        angle_min = -(zero - min) * 0.9        （0.1 度单位，所以乘 0.9 而不是 0.09）
 *        angle_max = +(max - zero) * 0.9
 *    例：J1 零位 1500，下段 550us -> -495（= -49.5°）；上段 950us -> +855（= +85.5°）
 *    这样 angle=0 反算回去一定回到 pulse_zero，越界时也一定落在 min/max 上。
 * ------------------------------------------------------------------------ */
app_joint_cfg_t g_app_joint[APP_JOINT_NUM] = {
    /*  name       min    max   zero   amin    amax   dir */
    { "底座",    1100u, 2350u, 1725u, -563,   563,   1 },
    { "肩",       650u, 1300u,  975u, -293,   293,   1 },
    { "肘",       550u, 2450u, 1500u, -855,   855,   1 },
    { "夹爪",    1470u, 1580u, 1525u,  -50,    50,   1 },
};

uint8_t app_joint_is_valid(uint8_t idx)
{
    return (idx < APP_JOINT_NUM) ? 1u : 0u;
}

uint16_t app_joint_clamp_pulse(uint8_t idx, uint16_t pulse_us)
{
    const app_joint_cfg_t *cfg;

    if (app_joint_is_valid(idx) == 0u) {
        return pulse_us;
    }
    cfg = &g_app_joint[idx];

    if (pulse_us < cfg->pulse_min_us) {
        return cfg->pulse_min_us;
    }
    if (pulse_us > cfg->pulse_max_us) {
        return cfg->pulse_max_us;
    }
    return pulse_us;
}

int16_t app_joint_clamp_angle(uint8_t idx, int16_t angle_d01)
{
    const app_joint_cfg_t *cfg;

    if (app_joint_is_valid(idx) == 0u) {
        return angle_d01;
    }
    cfg = &g_app_joint[idx];

    if (angle_d01 < cfg->angle_min_d01) {
        return cfg->angle_min_d01;
    }
    if (angle_d01 > cfg->angle_max_d01) {
        return cfg->angle_max_d01;
    }
    return angle_d01;
}

/*
 * 角度 -> 脉宽。
 *
 * 全程整数运算，不引入浮点：
 *   1. F103C8 没有 FPU，浮点在中断/高频路径里又慢又容易带来抖动；
 *   2. 整数映射是「可复现」的 —— 同一个角度永远得到同一个脉宽，
 *      答辩时可以用计算器逐位核对，不会出现 1550us 和 1551us 飘来飘去。
 *
 * 归一化做法：先把角度换成 0~1000 的千分比，再按千分比取脉宽。
 * 用「先乘后除 + 加半个分母」实现四舍五入，避免整数除法直接截断带来的系统偏差。
 */
uint16_t app_joint_angle_to_pulse(uint8_t idx, int16_t angle_d01)
{
    const app_joint_cfg_t *cfg;
    int32_t span_a;
    int32_t span_p;
    int32_t a;
    int32_t num;
    int32_t p;

    if (app_joint_is_valid(idx) == 0u) {
        return 0u;
    }
    cfg = &g_app_joint[idx];

    span_a = (int32_t)cfg->angle_max_d01 - (int32_t)cfg->angle_min_d01;
    span_p = (int32_t)cfg->pulse_max_us - (int32_t)cfg->pulse_min_us;

    /* 参数写错（上下限配反）时不要输出奇怪的值，直接退回零位 */
    if ((span_a <= 0) || (span_p <= 0)) {
        return cfg->pulse_zero_us;
    }

    a = (int32_t)app_joint_clamp_angle(idx, angle_d01);

    if (cfg->dir >= 0) {
        num = (a - (int32_t)cfg->angle_min_d01) * span_p;
    } else {
        /* 方向取反：角度最小/最大对调 */
        num = ((int32_t)cfg->angle_max_d01 - a) * span_p;
    }

    p = (int32_t)cfg->pulse_min_us + ((num + (span_a / 2)) / span_a);

    /* 双重保险：即使上面算错，也不会把越界脉宽放出去 */
    return app_joint_clamp_pulse(idx, (uint16_t)p);
}

/*
 * 脉宽 -> 角度（角度 -> 脉宽的逆运算）。
 * 用在两处：
 *   1. 标定时反推「现在这个脉宽对应多少度」，方便填表；
 *   2. 上位机把实测脉宽折算成角度显示。
 */
int16_t app_joint_pulse_to_angle(uint8_t idx, uint16_t pulse_us)
{
    const app_joint_cfg_t *cfg;
    int32_t span_a;
    int32_t span_p;
    int32_t p;
    int32_t num;
    int32_t offset;

    if (app_joint_is_valid(idx) == 0u) {
        return 0;
    }
    cfg = &g_app_joint[idx];

    span_a = (int32_t)cfg->angle_max_d01 - (int32_t)cfg->angle_min_d01;
    span_p = (int32_t)cfg->pulse_max_us - (int32_t)cfg->pulse_min_us;

    if ((span_a <= 0) || (span_p <= 0)) {
        return 0;
    }

    p = (int32_t)app_joint_clamp_pulse(idx, pulse_us);
    num = (p - (int32_t)cfg->pulse_min_us) * span_a;
    offset = (num + (span_p / 2)) / span_p;      /* 0 ~ span_a */

    if (cfg->dir >= 0) {
        return (int16_t)((int32_t)cfg->angle_min_d01 + offset);
    }
    return (int16_t)((int32_t)cfg->angle_max_d01 - offset);
}
