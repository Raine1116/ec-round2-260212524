/**
 ******************************************************************************
 * @file    app_motion.c
 * @brief   多轴联动实现（T2）
 ******************************************************************************
 */

#include "app_motion.h"
#include "app_profile.h"

/* 全模块只有这一个状态变量：机械臂同一时刻只可能在做一件事 */
static app_motion_t s_m;

/* 取绝对值（0.1 度范围，int16 不会溢出） */
static int16_t abs_i16(int16_t v)
{
    return (v < 0) ? (int16_t)(-v) : v;
}

void app_motion_reset(const int16_t *cur_d01)
{
    uint8_t i;

    for (i = 0u; i < APP_JOINT_NUM; i++)
    {
        int16_t v = (cur_d01 != 0) ? cur_d01[i] : (int16_t)0;
        s_m.start_d01[i] = v;
        s_m.tgt_d01[i]   = v;
        s_m.out_d01[i]   = v;
    }
    s_m.dur_ms     = 0u;
    s_m.elapsed_ms = 0u;
    s_m.pos_pm     = (uint16_t)APP_PROFILE_FULL;
    s_m.profile    = (uint8_t)APP_PROFILE_SCURVE;
    s_m.busy       = 0u;
}

uint32_t app_motion_estimate_ms(const int16_t *cur_d01, const int16_t *tgt_d01)
{
    int16_t  max_delta = 0;
    uint32_t ms;
    uint8_t  i;

    for (i = 0u; i < APP_JOINT_NUM; i++)
    {
        int16_t d = abs_i16((int16_t)(tgt_d01[i] - cur_d01[i]));
        if (d > max_delta)
        {
            max_delta = d;
        }
    }

    if (max_delta < 1)
    {
        return 0u;                      /* 没位移，不用动 */
    }

    /* max_delta 单位 0.1 度；速度单位 0.1 度/秒
     * ms = delta / rate(每秒) * 1000 */
    ms = ((uint32_t)max_delta * 1000u) / APP_MOTION_MAX_RATE_D01_PER_S;

    if (ms < APP_MOTION_MIN_MS)
    {
        ms = APP_MOTION_MIN_MS;
    }
    if (ms > APP_MOTION_MAX_MS)
    {
        ms = APP_MOTION_MAX_MS;
    }
    return ms;
}

uint8_t app_motion_start(const int16_t *tgt_d01, uint32_t dur_ms, uint8_t profile)
{
    uint8_t i;
    uint8_t moved = 0u;

    if (tgt_d01 == 0)
    {
        return 0u;
    }

    /* 起点 = 当前输出角（不是上一个目标角），动作中途改目标也不会跳 */
    for (i = 0u; i < APP_JOINT_NUM; i++)
    {
        s_m.start_d01[i] = s_m.out_d01[i];
        s_m.tgt_d01[i]   = app_joint_clamp_angle(i, tgt_d01[i]);
        if (s_m.tgt_d01[i] != s_m.start_d01[i])
        {
            moved = 1u;
        }
    }

    if (moved == 0u)
    {
        s_m.busy = 0u;                  /* 目标就是当前姿态：什么都不用做 */
        return 0u;
    }

    if (dur_ms == 0u)
    {
        dur_ms = app_motion_estimate_ms(s_m.start_d01, s_m.tgt_d01);
    }
    if (dur_ms < APP_MOTION_MIN_MS)
    {
        dur_ms = APP_MOTION_MIN_MS;
    }
    if (dur_ms > APP_MOTION_MAX_MS)
    {
        dur_ms = APP_MOTION_MAX_MS;
    }

    s_m.dur_ms     = dur_ms;
    s_m.elapsed_ms = 0u;
    s_m.pos_pm     = 0u;
    s_m.profile    = profile;
    s_m.busy       = 1u;
    return 1u;
}

uint8_t app_motion_tick(uint32_t dt_ms)
{
    uint8_t  i;
    uint16_t pm;

    if (s_m.busy == 0u)
    {
        return 0u;
    }

    s_m.elapsed_ms += dt_ms;

    pm = app_profile_pos_pm(s_m.profile, s_m.elapsed_ms, s_m.dur_ms);
    s_m.pos_pm = pm;

    for (i = 0u; i < APP_JOINT_NUM; i++)
    {
        s_m.out_d01[i] = app_profile_lerp(s_m.start_d01[i], s_m.tgt_d01[i], pm);
    }

    if (pm >= (uint16_t)APP_PROFILE_FULL)
    {
        /* 到位：把输出钉死在目标上，避免取整留下 1 个单位的残差 */
        for (i = 0u; i < APP_JOINT_NUM; i++)
        {
            s_m.out_d01[i] = s_m.tgt_d01[i];
        }
        s_m.busy = 0u;
    }

    return 1u;
}

uint8_t app_motion_busy(void)
{
    return s_m.busy;
}

uint16_t app_motion_progress(void)
{
    return s_m.pos_pm;
}

const int16_t *app_motion_out(void)
{
    return s_m.out_d01;
}

const int16_t *app_motion_target(void)
{
    return s_m.tgt_d01;
}
