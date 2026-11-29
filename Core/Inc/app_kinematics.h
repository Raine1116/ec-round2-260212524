/**
  ******************************************************************************
  * @file    app_kinematics.h
  * @brief   A1 运动学逆解（选做）
  *
  * 这台臂的几何（从底座往上数）：
  *
  *        z
  *        ^       夹爪
  *        |        ●  ← 末端点 (x, y, z)
  *        |       /
  *        |      / L2   小臂（肘 -> 末端）
  *        |     ●      肘 J3
  *        |    /
  *        |   / L1     大臂（肩 -> 肘）
  *        |  ●         肩 J2，安装高度 H
  *        | /
  *        ●────────────▶ r  底座 J1 绕 z 轴转，把 (x,y) 压成半径 r
  *
  * 所以逆解分两步：
  *   1) 底座：q1 = atan2(y, x)
  *   2) 平面两连杆（r, z-H）：余弦定理求肩、肘
  *
  * 注意：本模块只做数学，不碰 PWM、不碰标定表，因此可以在 PC 上单独跑单元测试。
  ******************************************************************************
  */
#ifndef APP_KINEMATICS_H
#define APP_KINEMATICS_H

#include <stdint.h>

/* ---- 连杆尺寸（mm）：2026-11-29 实测，单位 mm，中心到中心 ---- */
/* 实测方法见 docs/A1量取示意.png：①肩轴 ②肘轴 ③爪尖 */
/* 肩关节轴心 -> 肘关节轴心 */
#ifndef KIN_L1_MM
#define KIN_L1_MM    50
#endif
/* 肘关节轴心 -> 夹爪尖端（夹爪闭合时的最前端） */
#ifndef KIN_L2_MM
#define KIN_L2_MM   140
#endif
/* 桌面（台面）-> 肩关节轴心的垂直高度 */
#ifndef KIN_H_MM
#define KIN_H_MM   160
#endif

/* 逆解结果码：0 表示成功，非 0 都是"拒绝执行"，并把原因带给调用者 */
typedef enum {
    KIN_OK              = 0,
    KIN_ERR_TOO_FAR     = 1,   /* 目标超出大臂+小臂的总长（够不着） */
    KIN_ERR_TOO_CLOSE   = 2,   /* 目标落在大臂与小臂之差的球内（折叠不进） */
    KIN_ERR_SINGULAR    = 3,   /* 完全伸直或完全折叠，雅可比奇异 */
    KIN_ERR_JOINT_LIMIT = 4,   /* 解出来但超出该关节标定的软限位 */
    KIN_ERR_BAD_ARG     = 5    /* 传了空指针 */
} app_kin_result_t;

/**
  * @brief  逆解：末端位置 (x, y, z) -> 三个关节角
  * @param  x_mm / y_mm / z_mm  末端目标位置，单位 mm，原点在底座转轴与台面交点
  * @param  q_d01              输出：底座/肩/肘三个关节角，单位 0.1°
  *                            （与 app_joint 的角度单位一致，可直接喂给 g_app_joint）
  * @retval app_kin_result_t   0 = 成功；其它 = 拒绝执行的原因
  *
  * 只解"肘上"那一组解（真实机械臂的装配方式决定了解只有一组可用）。
  */
uint8_t app_kin_inverse(int32_t x_mm, int32_t y_mm, int32_t z_mm, int16_t q_d01[3]);

/**
  * @brief  同上，但**不查关节软限位**，只做纯三角解算。
  *         给单元测试验证"三角对不对"用；固件里请用 app_kin_inverse()。
  */
uint8_t app_kin_inverse_raw(int32_t x_mm, int32_t y_mm, int32_t z_mm, int16_t q_d01[3]);

/**
  * @brief  正解：三个关节角 -> 末端位置，给单元测试做往返校验用
  * @retval 0 = 成功（指针非空）
  */
uint8_t app_kin_forward(const int16_t q_d01[3], int32_t pos_mm[3]);

/**
  * @brief  可达性判定：只算"能不能到"，不解角度
  * @retval 0 = 可达；非 0 = 不可达（原因同上）
  */
uint8_t app_kin_reachable(int32_t x_mm, int32_t y_mm, int32_t z_mm);

#endif /* APP_KINEMATICS_H */
