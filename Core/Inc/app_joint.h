/**
  ******************************************************************************
  * @file    app_joint.h
  * @brief   关节标定参数与「角度 <-> 脉宽」映射（T1 / T3）
  *
  * 这一层只做纯计算，不碰任何硬件寄存器，所以：
  *   - 可以拿到电脑上单独跑单元测试（算错了不用烧板子就知道）
  *   - 答辩时「映射参数写在哪」这个问题，答案就是这里的一张表
  *
  * 单位约定（和任务书附件一保持一致，不要自己发明）：
  *   脉宽 pulse_xx_us   : 微秒，整数
  *   角度 angle_xx_d01  : 0.1 度，int16（900 表示 90.0°）
  ******************************************************************************
  */
#ifndef APP_JOINT_H
#define APP_JOINT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 关节数量：四自由度机械臂 */
#define APP_JOINT_NUM   4u

/*
 * 关节编号。
 * 这个顺序必须和 TIM3 的通道顺序一致：
 *   底座 = CH1(PA6)、肩 = CH2(PA7)、肘 = CH3(PB0)、夹爪 = CH4(PB1)
 * 一旦硬件接线改了，只改这里的顺序，上层代码不用动。
 */
typedef enum {
    APP_JOINT_BASE  = 0,   /* 底座旋转 */
    APP_JOINT_SHLD  = 1,   /* 肩关节   */
    APP_JOINT_ELBOW = 2,   /* 肘关节   */
    APP_JOINT_CLAW  = 3    /* 夹爪开合 */
} app_joint_id_t;

/*
 * 单个关节的标定参数。
 *
 * pulse_min_us / pulse_max_us : 标定得到的「安全脉宽范围」。
 *        超出这个范围的脉宽会顶到机械限位，舵机堵转、拉大电流、扫齿。
 *        任务书要求「不得输出超出舵机行程的脉宽」，靠这两个字段兜住。
 *
 * pulse_zero_us : 零位（回零目标）。装配时应让摇臂在 pulse_zero 位置上对中。
 *
 * angle_min_d01 / angle_max_d01 : 该关节允许的逻辑角度范围（软限位）。
 *
 * dir : 方向。+1 表示「角度增大 → 脉宽增大」，-1 表示反过来。
 *       左右对称的关节常常要取不同符号，靠它统一，不用在代码里到处写负号。
 */
typedef struct {
    const char *name;
    uint16_t    pulse_min_us;
    uint16_t    pulse_max_us;
    uint16_t    pulse_zero_us;
    int16_t     angle_min_d01;
    int16_t     angle_max_d01;
    int8_t      dir;
} app_joint_cfg_t;

/* 全局标定表。定义为非 const，方便标定模式在运行时临时改。 */
extern app_joint_cfg_t g_app_joint[APP_JOINT_NUM];

/* 索引合法性检查：越界访问比算错更危险，所有对外函数第一步都先查它 */
uint8_t app_joint_is_valid(uint8_t idx);

/* 把脉宽夹到该关节的安全范围内，返回夹紧后的值 */
uint16_t app_joint_clamp_pulse(uint8_t idx, uint16_t pulse_us);

/* 把角度夹到该关节的软限位内，返回夹紧后的值（0.1 度） */
int16_t app_joint_clamp_angle(uint8_t idx, int16_t angle_d01);

/* 角度 -> 脉宽。内部先夹角度，所以永远不会输出越界脉宽。 */
uint16_t app_joint_angle_to_pulse(uint8_t idx, int16_t angle_d01);

/* 脉宽 -> 角度。用于「实测角」反查，以及标定时反推当前角度。 */
int16_t app_joint_pulse_to_angle(uint8_t idx, uint16_t pulse_us);

#ifdef __cplusplus
}
#endif

#endif /* APP_JOINT_H */
