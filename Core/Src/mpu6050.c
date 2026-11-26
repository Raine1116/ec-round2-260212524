/**
  ******************************************************************************
  * @file    mpu6050.c
  * @brief   MPU6050 驱动实现
  ******************************************************************************
  */
#include "mpu6050.h"
#include "i2c.h"        /* hi2c1 */
#include "main.h"       /* HAL_Delay / HAL_GetTick */
#include <math.h>       /* atan2f */
#include <stddef.h>     /* NULL */

/* ---- 寄存器地址（见 InvenSense PS-MPU-6000A 寄存器手册第 4 章） ---- */
/* 7 位地址由 AD0 引脚决定：AD0 接地 = 0x68，AD0 接高 = 0x69。
 * 很多模块把 AD0 引出到排针上却不接到 GND，悬空时读数就是 0x69，
 * 这时用 0x68 去读写会一直 NAK——所以两个都要试，而不是写死一个。 */
#define MPU_ADDR_AD0_LOW     0x68u
#define MPU_ADDR_AD0_HIGH    0x69u
#define MPU_REG_SMPLRT_DIV   0x19u
#define MPU_REG_CONFIG       0x1Au
#define MPU_REG_GYRO_CONFIG  0x1Bu
#define MPU_REG_ACCEL_CONFIG 0x1Cu
#define MPU_REG_ACCEL_XOUT_H 0x3Bu         /* 从这里连续读 14 字节 = 加速度+温度+角速度 */
#define MPU_REG_PWR_MGMT_1   0x6Bu
#define MPU_REG_WHO_AM_I     0x75u

#define MPU_TIMEOUT_MS       10u           /* 单次 I2C 传输超时：400kHz 下 14 字节约 0.35ms */
#define MPU_ACC_LSB_PER_G    16384.0f      /* ±2g 量程：16384 LSB = 1g */
#define MPU_RAD_TO_DEG       57.29578f
#define MPU_ACC_1G_M2        (268435456LL) /* 16384²：合矢量平方的"标准值"，用来筛坏样本 */

static mpu6050_sample_t s_sample;

/* 探活成功后定下来的 7 位地址，供后续所有读写使用 */
static uint8_t s_addr7 = MPU_ADDR_AD0_LOW;

/* 上一次读到的 WHO_AM_I 原始值（初始化失败时也要能看到，方便判断是哪种芯片） */
static uint8_t s_who_raw = 0u;

/* 当前实际的 I2C 速率，初始化时可能从 400kHz 降到 100kHz */
static uint32_t s_i2c_hz = 400000u;

/* 安装方向：模块平放时重力可能落在 +Z 也可能落在 -Z（装反/翻面），
 * 校准时测出符号存下来，算角度时再统一翻正，这样公式不用改。
 * 不写死成常量，是因为传感器最终要装到小臂上，朝向取决于机械结构。 */
static float   s_az_sign   = 1.0f;
static int16_t s_az_mean   = 0;     /* 校准时测到的 az 平均值，用于上层打印 */
static int16_t s_ay_mean   = 0;     /* 校准时测到的 ay 平均值，用来判断 Y 轴是否水平 */
static uint8_t s_pitch_ok  = 0u;    /* 校准时 Y 轴是否大致水平，否则 pitch 不准 */

/* 最近一次采样的合矢量，单位 0.001g（正常应接近 1000）。
 * 它偏离 1000 说明样本不可信，答辩演示时可以直接拿这个数字证明数据质量。 */
static int16_t s_mag_mg = 0;

/* 诊断用：另外一路俯仰角 = atan2(ay, az)。
 * pitch 用的是 atan2(ax, az)，它只在"绕 Y 轴转"时才有 1:1 响应；
 * 如果模块装歪了、敏感轴其实是 X，那只有这一路会跟手。
 * 两路同时打印，手抬一下大臂看哪个跟着变，就能一步定位装没装对。 */
static int16_t s_pitch_y_d01 = 0;

/* HAL 的 I2C 接口要的是"7 位地址左移一位"的形式 */
static uint16_t mpu_hal_addr(void)
{
  return (uint16_t)((uint16_t)s_addr7 << 1);
}

/* 零偏：加速度只校水平两轴（az 承载重力，减掉就把重力也减没了），角速度三轴全校 */
static float   s_ax_bias_g = 0.0f;
static float   s_ay_bias_g = 0.0f;
static int16_t s_gx_bias   = 0;
static int16_t s_gy_bias   = 0;
static int16_t s_gz_bias   = 0;

static uint8_t mpu_write_reg(uint8_t reg, uint8_t value)
{
  HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c1, mpu_hal_addr(), (uint16_t)reg,
                                           I2C_MEMADD_SIZE_8BIT,
                                           &value, 1u, MPU_TIMEOUT_MS);
  return (st == HAL_OK) ? 1u : 0u;
}

/**
  * @brief  读 14 字节原始数据，填进 out（不做任何换算，供校准与更新共用）
  */
static uint8_t mpu_read_raw(mpu6050_sample_t *out)
{
  uint8_t buf[14];

  if (HAL_I2C_Mem_Read(&hi2c1, mpu_hal_addr(), (uint16_t)MPU_REG_ACCEL_XOUT_H,
                       I2C_MEMADD_SIZE_8BIT, buf, 14u, MPU_TIMEOUT_MS) != HAL_OK)
  {
    return 0u;
  }

  /* 芯片内部是大端（高字节在前）。一次连读 14 字节，
   * 而不是逐个寄存器读——否则 6 个轴的时间戳会差几百微秒，动态时算出的角度是错的。 */
  out->ax = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
  out->ay = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
  out->az = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
  out->gx = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
  out->gy = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
  out->gz = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

  /* buf[6..7] 是芯片温度，本考核用不到，跳过 */

  return 1u;
}

uint8_t mpu6050_scan(uint8_t *found, uint8_t max_found)
{
  uint8_t count = 0u;

  for (uint16_t a = 0x08u; a <= 0x77u; a++)
  {
    /* 只发地址、不读数据：从机回 ACK 就说明这颗地址上有人 */
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2u, MPU_TIMEOUT_MS) == HAL_OK)
    {
      if ((found != NULL) && (count < max_found))
      {
        found[count] = (uint8_t)a;
      }
      count++;
    }
  }
  return count;
}

uint8_t mpu6050_addr(void)
{
  return s_addr7;
}

uint8_t mpu6050_who_raw(void)
{
  return s_who_raw;
}

uint32_t mpu6050_bus_hz(void)
{
  return s_i2c_hz;
}

/* 读 WHO_AM_I：两个可能地址都试一遍，都 NAK 就返回 0 */
static uint8_t mpu_read_who(uint8_t *who)
{
  static const uint8_t cands[2] = {MPU_ADDR_AD0_LOW, MPU_ADDR_AD0_HIGH};

  for (uint8_t i = 0u; i < 2u; i++)
  {
    s_addr7 = cands[i];
    if (HAL_I2C_Mem_Read(&hi2c1, mpu_hal_addr(), (uint16_t)MPU_REG_WHO_AM_I,
                         I2C_MEMADD_SIZE_8BIT, who, 1u, MPU_TIMEOUT_MS) == HAL_OK)
    {
      return 1u;
    }
  }
  return 0u;
}

/* 运行时改 I2C 速率：DeInit 会把外设和引脚都复位，再 Init 重新按新速率算 CCR。
 * 面包板 + 20cm 杜邦线的分布电容远大于 PCB，400kHz 常常"地址能应答、数据读不出"，
 * 降到 100kHz 一般立刻就好——这是这类连线最典型的症状。 */
static void mpu_set_bus_hz(uint32_t hz)
{
  (void)HAL_I2C_DeInit(&hi2c1);
  hi2c1.Init.ClockSpeed = hz;
  (void)HAL_I2C_Init(&hi2c1);
  s_i2c_hz = hz;
}

/* 常见型号的 WHO_AM_I。市场上的"MPU6050 模块"实际芯片可能是 MPU6500/9250
 * 或兼容片，寄存器映射基本一致，能读数据就能用，不该因为 ID 不是 0x68 就判死。 */
static uint8_t mpu_who_supported(uint8_t who)
{
  switch (who)
  {
    case 0x68u:   /* MPU6050 / MPU6000，任务书指定的型号 */
    case 0x70u:   /* MPU6500 */
    case 0x71u:   /* MPU9250 */
    case 0x73u:   /* MPU9250（另一版 ID） */
    case 0x98u:   /* 常见兼容片 */
      return 1u;
    default:
      return 0u;
  }
}

uint8_t mpu6050_init(void)
{
  uint8_t who = 0u;

  /* 第一步永远是读 WHO_AM_I：通信没通之前做任何配置都没有意义。
   * 注意 WHO_AM_I 的值和 7 位地址是两回事：
   * 地址由 AD0 决定（0x68 或 0x69），而 WHO_AM_I 是芯片型号标识。 */
  if (mpu_read_who(&who) == 0u)
  {
    /* 400kHz 读不出来，降到 100kHz 再试一次 */
    mpu_set_bus_hz(100000u);
    if (mpu_read_who(&who) == 0u)
    {
      return 0u;
    }
  }

  s_who_raw = who;

  if (mpu_who_supported(who) == 0u)
  {
    return 0u;      /* 芯片不认，但 s_who_raw 已经记下来了，上层可以打印出来 */
  }

  /* 退出睡眠：上电默认是 sleep 模式，不写这一位所有数据都是死的 */
  if (mpu_write_reg(MPU_REG_PWR_MGMT_1, 0x00u) == 0u) { return 0u; }
  HAL_Delay(50u);                                     /* 唤醒后等内部振荡器稳定 */

  (void)mpu_write_reg(MPU_REG_SMPLRT_DIV, 0x09u);     /* 采样率 = 1kHz/(1+9) = 100Hz */
  (void)mpu_write_reg(MPU_REG_CONFIG, 0x03u);         /* 数字低通 44Hz，滤掉电机与齿轮高频噪声 */
  (void)mpu_write_reg(MPU_REG_GYRO_CONFIG, 0x00u);    /* 角速度 ±250°/s，131 LSB/(°/s) */
  (void)mpu_write_reg(MPU_REG_ACCEL_CONFIG, 0x00u);   /* 加速度 ±2g，16384 LSB/g */

  return 1u;
}

uint8_t mpu6050_update(void)
{
  mpu6050_sample_t raw;
  mpu6050_sample_t best;
  int64_t best_err = 0;
  int64_t best_m2  = 0;
  uint8_t got = 0u;
  float ax, ay, az, pitch_deg, pitch_y_deg;

  /* 连读 3 次，挑"合矢量最接近 1g"的那一拍。
   * 加速度计的合矢量在任何姿态下都必须等于 1g（16384），
   * 所以偏离 1g 的样本一定是坏的（I²C 误码、线太长被舵机干扰、或者正好在抖）。
   * 传感器装到机械臂上以后线挨着舵机走，400kHz 下偶发误码会让 az 在 1000~8000 之间乱跳，
   * 这里做一次"三选一"就能把坏样本挡掉，不用改总线速度。 */
  for (uint8_t i = 0u; i < 3u; i++)
  {
    mpu6050_sample_t r;
    int64_t m2;
    int64_t err;

    if (mpu_read_raw(&r) == 0u)
    {
      continue;
    }

    m2  = (int64_t)r.ax * r.ax + (int64_t)r.ay * r.ay + (int64_t)r.az * r.az;
    err = m2 - MPU_ACC_1G_M2;
    if (err < 0) { err = -err; }

    if ((got == 0u) || (err < best_err))
    {
      best     = r;
      best_err = err;
      best_m2  = m2;
      got      = 1u;
    }
  }

  if (got == 0u)
  {
    return 0u;
  }

  raw = best;
  s_mag_mg = (int16_t)(sqrtf((float)best_m2) / MPU_ACC_LSB_PER_G * 1000.0f);

  /* 扣掉零偏后的值才是"真实读数" */
  s_sample.ax = (int16_t)((float)raw.ax - s_ax_bias_g * MPU_ACC_LSB_PER_G);
  s_sample.ay = (int16_t)((float)raw.ay - s_ay_bias_g * MPU_ACC_LSB_PER_G);
  s_sample.az = raw.az;                               /* az 不减：它承载重力 */
  s_sample.gx = (int16_t)(raw.gx - s_gx_bias);
  s_sample.gy = (int16_t)(raw.gy - s_gy_bias);
  s_sample.gz = (int16_t)(raw.gz - s_gz_bias);

  ax = (float)s_sample.ax / MPU_ACC_LSB_PER_G;
  /* az 乘上安装方向符号：模块正面朝上时重力在 +Z，翻过来就在 -Z，
   * 不翻正的话 atan2(0, -1g) 会算出 ±180°，pitch 一直在正负 180 之间跳。 */
  az = ((float)s_sample.az / MPU_ACC_LSB_PER_G) * s_az_sign;

  /* 俯仰角 = 重力在 X-Z 平面投影的方向。
   * 用 atan2f 而不是 atanf：az 接近 0 时不会除零，且能区分正负象限。 */
  pitch_deg = atan2f(ax, az) * MPU_RAD_TO_DEG;
  s_sample.pitch_d01 = (int16_t)(pitch_deg * 10.0f);  /* 转成 0.1°，与协议单位一致 */

  /* 诊断用：另一路 = atan2(ay, az)。两者只有一个是"真"的俯仰角，
   * 取决于模块哪根轴与关节转轴平行。上层把两路一起打印，一眼就能看出。 */
  ay = (float)s_sample.ay / MPU_ACC_LSB_PER_G;
  pitch_y_deg  = atan2f(ay, az) * MPU_RAD_TO_DEG;
  s_pitch_y_d01 = (int16_t)(pitch_y_deg * 10.0f);

  return 1u;
}

uint8_t mpu6050_calibrate(uint16_t samples)
{
  int32_t sx = 0, sy = 0, sz = 0;
  int32_t gx = 0, gy = 0, gz = 0;
  uint16_t n = 0u;
  mpu6050_sample_t raw;

  for (uint16_t i = 0u; i < samples; i++)
  {
    if (mpu_read_raw(&raw) == 0u)
    {
      return 0u;                     /* 中途失败就整体作废，宁可重来也不用半套零偏 */
    }
    sx += raw.ax;
    sy += raw.ay;
    sz += raw.az;
    gx += raw.gx;
    gy += raw.gy;
    gz += raw.gz;
    n++;
    HAL_Delay(5u);                   /* 5ms × 100 次 = 0.5s，覆盖若干采样周期取平均 */
  }

  if (n == 0u)
  {
    return 0u;
  }

  s_az_mean = (int16_t)(sz / (int32_t)n);
  s_ay_mean = (int16_t)(sy / (int32_t)n);

  /* 关键：X/Y 的均值只有在"传感器接近水平"时才等于零偏。
   * 传感器装到机械臂上以后通常是斜的（本机大臂上约 65°），
   * 这时 ax 的均值里有 0.8g 的真实重力分量，把它当零偏减掉，
   * 算出来的合矢量就只剩 0.3~0.5g——表现就是 pitch 完全不可信。
   * 所以先看 |az|：重力基本都压在 Z 轴上（>0.8g）才校 X/Y，否则一律不校。 */
  if (fabsf((float)s_az_mean / MPU_ACC_LSB_PER_G) > 0.8f)
  {
    s_ax_bias_g = ((float)sx / (float)n) / MPU_ACC_LSB_PER_G;
    s_ay_bias_g = ((float)sy / (float)n) / MPU_ACC_LSB_PER_G;
  }
  else
  {
    s_ax_bias_g = 0.0f;
    s_ay_bias_g = 0.0f;
  }

  s_gx_bias = (int16_t)(gx / (int32_t)n);
  s_gy_bias = (int16_t)(gy / (int32_t)n);
  s_gz_bias = (int16_t)(gz / (int32_t)n);

  /* 安装方向：静止时 az 为负说明模块反着装，翻正后 atan2 才不会跳到 ±180° */
  s_az_sign = (s_az_mean < 0) ? -1.0f : 1.0f;

  /* pitch 用的是 atan2(ax, az)，它假设"绕 Y 轴转、重力落在 X-Z 平面"，
   * 也就是 Y 轴必须大致水平。倾斜安装没关系（重力照样在 X-Z 平面里），
   * 但要是 Y 轴歪得厉害，重力就跑到 Y 上去了，这个公式就不成立。
   * 所以判据看的是 |ay|，而不是之前那个"Z 轴有没有吃到重力"。 */
  s_pitch_ok = (fabsf((float)s_ay_mean / MPU_ACC_LSB_PER_G) < 0.3f) ? 1u : 0u;

  return 1u;
}

const mpu6050_sample_t *mpu6050_last(void)
{
  return &s_sample;
}

float mpu6050_az_sign(void)
{
  return s_az_sign;
}

int16_t mpu6050_az_mean(void)
{
  return s_az_mean;
}

uint8_t mpu6050_pitch_valid(void)
{
  return s_pitch_ok;
}

/* 诊断接口：atan2(ay, az) 算出的另一路俯仰角（0.1°）。
 * 主用 pitch 是 atan2(ax, az)；两路一起看就能判断模块的敏感轴到底是哪一根。 */
int16_t mpu6050_pitch_y_d01(void)
{
  return s_pitch_y_d01;
}

int16_t mpu6050_mag_mg(void)
{
  return s_mag_mg;
}
