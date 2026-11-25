/**
 ******************************************************************************
 * @file    app_profile.h
 * @brief   速度规划（梯形 / S 曲线）—— 把"一次大位移"拆成多拍小位移
 ******************************************************************************
 *
 * 为什么需要它（T2 的核心）：
 *   直接把四路脉宽从 1500us 跳到 2400us，舵机会以最大速度猛冲过去，
 *   起停两下都是"啪"的一跳，到位还会过冲。任务书要求"角速度无跳变、
 *   无明显过冲"。
 *
 *   做法不是改变终点，而是改变"每一拍走多少"：
 *     阶跃（profile=0）：一拍到位，允许，但会甩
 *     梯形（profile=1）：先匀加速、匀速、再匀减速 —— 速度是折线
 *     S 曲线（profile=2）：速度是钟形曲线，起停更柔，最不容易甩
 *
 * 本模块只负责一件事：
 *   给定"已经过了多少毫秒"和"总共要走多少毫秒"，
 *   算出"现在应该走完整个行程的千分之几"（0~1000）。
 *   它不碰 PWM、不知道关节、不知道角度——所以可以脱离硬件单独测。
 *
 ******************************************************************************
 */

#ifndef APP_PROFILE_H
#define APP_PROFILE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 进度用"千分之几"表示，1000 就是走完。
 * 用整数而不是 float：F103C8 没有浮点单元，中断里跑 float 会很慢且抖动。 */
#define APP_PROFILE_FULL   1000u

/* 任务书附件一 0x20 帧里的 profile 字段，数值必须一一对应 */
typedef enum
{
    APP_PROFILE_STEP   = 0,   /* 阶跃：一拍到位 */
    APP_PROFILE_TRAP   = 1,   /* 梯形速度 */
    APP_PROFILE_SCURVE = 2    /* S 曲线速度 */
} app_profile_t;

/**
 * @brief  算出当前时刻的归一化进度
 * @param  kind        速度曲线类型（值来自协议 0x20 帧的 profile 字段）
 * @param  elapsed_ms  从开始动到现在过了多少毫秒
 * @param  dur_ms      整段动作预计用多少毫秒（0 表示按"最短"处理，即阶跃）
 * @return 0~1000 的进度；elapsed_ms >= dur_ms 时一定返回 1000
 * @note   纯函数、无全局状态、可重入，方便主机端单测
 */
uint16_t app_profile_pos_pm(uint8_t kind, uint32_t elapsed_ms, uint32_t dur_ms);

/**
 * @brief  把进度换算成这一拍的角度
 * @param  start_d01  起始角（0.1 度）
 * @param  tgt_d01    目标角（0.1 度）
 * @param  pm         0~1000 的进度
 * @return 插值后的角度（0.1 度）
 * @note   整数运算，向零取整；保证 pm=0 返回 start、pm=1000 返回 tgt（不出偏差）
 */
int16_t app_profile_lerp(int16_t start_d01, int16_t tgt_d01, uint16_t pm);

#ifdef __cplusplus
}
#endif

#endif /* APP_PROFILE_H */
