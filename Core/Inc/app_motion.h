/**
 ******************************************************************************
 * @file    app_motion.h
 * @brief   多轴联动 —— 四轴同时出发、同时到位（T2）
 ******************************************************************************
 *
 * 任务书 T2 的要求翻译成工程语言：
 *
 *   1.「底座、肩、肘同时出发、同时到位」
 *        → 一次动作只允许有一个「总时长」，四轴共用它。不能各轴各走各的。
 *
 *   2.「插补周期不低于 200Hz」
 *        → 每 5ms 算一次新角度（200Hz），而不是收到目标角就一步跳过去。
 *
 *   3.「采用梯形或 S 曲线速度规划」
 *        → 用 app_profile.c 的曲线决定「每一拍走全程的千分之几」。
 *
 *   4.「相邻两拍的角度增量连续，不允许出现阶跃」
 *        → 因为曲线本身连续，且每拍只推进一点点，所以增量自然连续；
 *          唯一要小心的是「切换动作的瞬间」——新动作必须从当前实际角出发，
 *          不能从上一个目标角出发（那样会跳）。
 *
 * 为什么「走得远的轴」和「走得近的轴」能同时到位：
 *   所有轴共用同一个进度 pm（0~1000），各自的位移 = (目标-起点) × pm/1000。
 *   走得远的轴每拍走得多、走得近的每拍走得少，但都在 pm=1000 时一起归零。
 *   这就是「按行程归一化」，也是四轴同步的本质。
 *
 ******************************************************************************
 */

#ifndef APP_MOTION_H
#define APP_MOTION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "app_joint.h"

/* 插补周期：5ms = 200Hz。任务书要求「不低于 200Hz」，
 * 再快的话 115200 的串口打印会打断节拍，收益也不大。 */
#define APP_MOTION_TICK_MS      5u

/* 自动估算时长时用的最高角速度。
 * SG90 空载 0.1s/60° = 600°/s，但带载会明显变慢，取 400°/s（0.1 度单位就是 4000）
 * 作为「最快也快不过它」的上限，避免 duration=0 时算出个不可能完成的时长。 */
#define APP_MOTION_MAX_RATE_D01_PER_S   4000u

/* 时长的上下限：太短会甩，太长答辩演示就慢了 */
#define APP_MOTION_MIN_MS       80u
#define APP_MOTION_MAX_MS       8000u

typedef struct {
    int16_t  start_d01[APP_JOINT_NUM];
    int16_t  tgt_d01[APP_JOINT_NUM];
    int16_t  out_d01[APP_JOINT_NUM];
    uint32_t dur_ms;
    uint32_t elapsed_ms;
    uint16_t pos_pm;
    uint8_t  profile;
    uint8_t  busy;
} app_motion_t;

/* 用当前实际角初始化（上电回零后用一次） */
void app_motion_reset(const int16_t *cur_d01);

/**
 * @brief 估算走完这段位移需要多少毫秒（duration=0 时用）
 * @param cur_d01      当前角
 * @param tgt_d01      目标角
 * @return 毫秒；位移为 0 时返回 0
 */
uint32_t app_motion_estimate_ms(const int16_t *cur_d01, const int16_t *tgt_d01);

/**
 * @brief 启动一次四轴联动
 * @param tgt_d01  目标角（4 个，0.1 度）；函数内部会先按软限位钳位
 * @param dur_ms   总时长；传 0 表示按 app_motion_estimate_ms 自动估算
 * @param profile  0=阶跃 1=梯形 2=S 曲线
 * @return 1 表示已启动
 * @note  起点取「当前输出角」而不是「上一个目标角」，
 *        所以动作中途改目标也不会跳变。
 */
uint8_t app_motion_start(const int16_t *tgt_d01, uint32_t dur_ms, uint8_t profile);

/**
 * @brief 推进一拍（每 APP_MOTION_TICK_MS 调一次）
 * @param dt_ms 距上一拍的毫秒数
 * @return 1 表示输出有更新（含「这一拍刚好到位」那次）
 */
uint8_t app_motion_tick(uint32_t dt_ms);

uint8_t         app_motion_busy(void);
uint16_t        app_motion_progress(void);          /* 0~1000 */
const int16_t  *app_motion_out(void);               /* 只读，4 个角度（0.1 度） */
const int16_t  *app_motion_target(void);            /* 只读，当前目标角 */

#ifdef __cplusplus
}
#endif

#endif /* APP_MOTION_H */
