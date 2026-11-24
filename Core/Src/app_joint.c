/**
  ******************************************************************************
  * @file    app_joint.c
  * @brief   关节标定参数与「角度 <-> 脉宽」映射（T1 / T3）
  ******************************************************************************
  */
#include "app_joint.h"

/* --------------------------------------------------------------------------
 *  标定表（默认值 = 上电即可跑的安全值，等实测后再逐项改）
 *
 *  500 / 2500us 是任务书写的「标称范围」；SG90 实测多在 500~2400us，
 *  这里先用标称值，等 11/25 标定出真实安全行程，把每一行的
 *  pulse_min_us / pulse_max_us 改成实测数字，并在注释里写清是怎么测的。
 *
 *  angle 范围先给 ±90°，正好 180° 全行程，等机械臂装好后按实际可达角度收窄。
 * ------------------------------------------------------------------------ */
app_joint_cfg_t g_app_joint[APP_JOINT_NUM] = {
    /*  name       min    max   zero   amin    amax   dir */
    { "底座",     500u, 2500u, 1500u, -900,   900,   1 },
    { "肩",       500u, 2500u, 1500u, -900,   900,   1 },
    { "肘",       500u, 2500u, 1500u, -900,   900,   1 },
    { "夹爪",     500u, 2500u, 1500u, -900,   900,   1 },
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
