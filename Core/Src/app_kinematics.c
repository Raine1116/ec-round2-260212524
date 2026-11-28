/**
  ******************************************************************************
  * @file    app_kinematics.c
  * @brief   A1 运动学逆解实现
  *
  * 全程用 float（只在"用户下了一条指令"时算一次，不在 200Hz 插补环里，
  * 所以浮点开销可以接受；插补环里仍然是整数）。
  *
  * 为什么不放在中断里：一次逆解约几十微秒，放在主循环收指令时算一次就够，
  * 每 5ms 的插补节拍只做插值，不重复解算。
  ******************************************************************************
  */
#include "app_kinematics.h"
#include "app_joint.h"

#include <math.h>

#define KIN_RAD2D01   (572.9577951f)   /* 1 rad = 57.29578° = 572.957795 (0.1°) */
#define KIN_D012RAD   (0.00174532925f) /* 1 个 0.1° = 0.00174533 rad */

/* 奇异判定阈值：cos(两连杆夹角) 离 ±1 太近就没法稳定解 */
#define KIN_SING_COS  0.99985f   /* 约 1° */

static float kin_absf(float v)
{
  return (v < 0.0f) ? -v : v;
}

uint8_t app_kin_reachable(int32_t x_mm, int32_t y_mm, int32_t z_mm)
{
  const float l1 = (float)KIN_L1_MM;
  const float l2 = (float)KIN_L2_MM;
  const float h  = (float)KIN_H_MM;
  float r;
  float d;
  float dz;

  r  = sqrtf((float)x_mm * (float)x_mm + (float)y_mm * (float)y_mm);
  dz = (float)z_mm - h;
  d  = sqrtf(r * r + dz * dz);

  if (d > (l1 + l2) - 1.0f) {          /* 减 1mm 留一点余量，别贴着极限解 */
    return (uint8_t)KIN_ERR_TOO_FAR;
  }
  if (d < kin_absf(l1 - l2) + 1.0f) {
    return (uint8_t)KIN_ERR_TOO_CLOSE;
  }
  return (uint8_t)KIN_OK;
}

/* 纯数学解算：只做三角，不查限位。
 * 单独拆出来是为了让单元测试能验证"三角对不对"，
 * 不受标定表里那几组狭窄软限位的干扰（实测肩只有 ±29°，很多点会被拒）。*/
static uint8_t kin_solve(int32_t x_mm, int32_t y_mm, int32_t z_mm, int16_t q_d01[3])
{
  const float l1 = (float)KIN_L1_MM;
  const float l2 = (float)KIN_L2_MM;
  const float h  = (float)KIN_H_MM;
  float r;
  float dz;
  float d;
  float cos_elbow;
  float elbow;
  float shoulder;
  float base;
  uint8_t rc;

  if (q_d01 == 0) {
    return (uint8_t)KIN_ERR_BAD_ARG;
  }

  rc = app_kin_reachable(x_mm, y_mm, z_mm);
  if (rc != (uint8_t)KIN_OK) {
    return rc;
  }

  r  = sqrtf((float)x_mm * (float)x_mm + (float)y_mm * (float)y_mm);
  dz = (float)z_mm - h;
  d  = sqrtf(r * r + dz * dz);

  /* ---- 肘：余弦定理 ---- */
  cos_elbow = (l1 * l1 + l2 * l2 - d * d) / (2.0f * l1 * l2);
  if (kin_absf(cos_elbow) > KIN_SING_COS) {
    return (uint8_t)KIN_ERR_SINGULAR;
  }
  elbow = acosf(cos_elbow) - 3.14159265f;

  /* ---- 肩：末端方位角 - 大臂内角 ---- */
  shoulder = atan2f(dz, r) - atan2f(l2 * sinf(elbow), l1 + l2 * cosf(elbow));

  /* ---- 底座：绕 z 轴 ---- */
  base = atan2f((float)y_mm, (float)x_mm);

  /* rad -> 0.1°；肩的零位对应大臂竖直向上，所以加 900（90.0°）*/
  q_d01[0] = (int16_t)(base     * KIN_RAD2D01);
  q_d01[1] = (int16_t)(shoulder * KIN_RAD2D01) + 900;
  q_d01[2] = (int16_t)(elbow    * KIN_RAD2D01);
  return (uint8_t)KIN_OK;
}

uint8_t app_kin_inverse_raw(int32_t x_mm, int32_t y_mm, int32_t z_mm, int16_t q_d01[3])
{
  return kin_solve(x_mm, y_mm, z_mm, q_d01);
}

uint8_t app_kin_inverse(int32_t x_mm, int32_t y_mm, int32_t z_mm, int16_t q_d01[3])
{
  int16_t raw[3] = { 0, 0, 0 };
  uint8_t rc;
  uint8_t i;

  rc = kin_solve(x_mm, y_mm, z_mm, raw);
  if (rc != (uint8_t)KIN_OK) {
    return rc;
  }

  /* 越限检查：拿标定表的软限位夹一遍，夹动了就说明这个解这台臂做不到 */
  for (i = 0u; i < 3u; i++) {
    int16_t c = app_joint_clamp_angle(i, raw[i]);

    if (c != raw[i]) {
      return (uint8_t)KIN_ERR_JOINT_LIMIT;
    }
    q_d01[i] = c;
  }
  return (uint8_t)KIN_OK;
}

uint8_t app_kin_forward(const int16_t q_d01[3], int32_t pos_mm[3])
{
  float base;
  float q2;
  float q3;
  float r;
  float dz;

  if ((q_d01 == 0) || (pos_mm == 0)) {
    return (uint8_t)KIN_ERR_BAD_ARG;
  }

  base = (float)q_d01[0] * KIN_D012RAD;
  q2   = ((float)q_d01[1] - 900.0f) * KIN_D012RAD;
  q3   = (float)q_d01[2] * KIN_D012RAD;

  r  = (float)KIN_L1_MM * cosf(q2) + (float)KIN_L2_MM * cosf(q2 + q3);
  dz = (float)KIN_L1_MM * sinf(q2) + (float)KIN_L2_MM * sinf(q2 + q3);

  pos_mm[0] = (int32_t)(r * cosf(base));
  pos_mm[1] = (int32_t)(r * sinf(base));
  pos_mm[2] = (int32_t)dz + KIN_H_MM;
  return (uint8_t)KIN_OK;
}
