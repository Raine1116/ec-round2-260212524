/**
  ******************************************************************************
  * @file    mpu6050.h
  * @brief   MPU6050 六轴姿态传感器驱动（硬件 I2C，400kHz）
  *
  * 本模块只负责"把芯片里的数搬出来并换算成角度"，
  * 不含任何控制逻辑，也不直接操作引脚——引脚和 I2C 外设由 CubeMX 生成的
  * i2c.c 负责，所以换一套板子只要重新生成 i2c.c，这里一行都不用改。
  ******************************************************************************
  */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

/* 一次采样的结果。角度统一用 0.1° 为单位、int16 存储，
 * 和任务书附件一协议里"角度单位 0.1°、有符号 16 位整数"保持一致，
 * 这样上报到上位机时不需要再做任何换算。 */
typedef struct
{
  int16_t ax;         /* 加速度原始值，±2g 量程，16384 LSB/g */
  int16_t ay;
  int16_t az;
  int16_t gx;         /* 角速度原始值，±250°/s 量程，131 LSB/(°/s) */
  int16_t gy;
  int16_t gz;
  int16_t pitch_d01;  /* 由重力方向算出的俯仰角，0.1°，已扣除零偏 */
} mpu6050_sample_t;

/**
  * @brief  探活 + 初始化（唤醒、设采样率、设量程）
  * @retval 1 成功；0 失败（读不到 WHO_AM_I 或写寄存器 NAK）
  */
uint8_t mpu6050_init(void);

/**
  * @brief  静止零偏校准。调用时模块必须静止放平，采 samples 次求平均。
  * @param  samples 采样次数，建议 100 次（约 1 秒）
  * @retval 1 成功；0 采样失败
  */
uint8_t mpu6050_calibrate(uint16_t samples);

/**
  * @brief  读一次加速度与角速度，并更新俯仰角
  * @retval 1 成功；0 I2C 读取失败（调用方据此进入安全态）
  */
uint8_t mpu6050_update(void);

/** @brief  取最近一次采样结果（只读指针，不要释放） */
const mpu6050_sample_t *mpu6050_last(void);

/**
  * @brief  扫描 I2C1 总线（7 位地址 0x08~0x77），把有应答的地址写进 found
  * @param  found     输出缓冲
  * @param  max_found 缓冲能放几个
  * @retval 实际应答的设备个数（可能大于 max_found，此时只写了前 max_found 个）
  * @note   作用是"分清到底是接线/供电坏了，还是地址不对"：
  *         扫不到任何设备 -> 总线本身有问题（供电、SDA/SCL 接反、无上拉）；
  *         扫到 0x69 而不是 0x68 -> 芯片是好的，只是 AD0 悬空/接高。
  */
uint8_t mpu6050_scan(uint8_t *found, uint8_t max_found);

/** @brief  当前实际使用的 7 位地址（初始化成功后才有意义） */
uint8_t mpu6050_addr(void);

/** @brief  最近一次读到的 WHO_AM_I 原始值（0 表示根本没读出来） */
uint8_t mpu6050_who_raw(void);

/** @brief  当前实际的 I2C 速率，单位 Hz（可能因降速而变成 100000） */
uint32_t mpu6050_bus_hz(void);

/** @brief  校准时测出的安装方向符号：+1 表示 Z 朝上，-1 表示 Z 朝下（装反） */
float mpu6050_az_sign(void);

/** @brief  校准时测到的 az 平均值（g 的重力投影，±16384 = ±1g） */
int16_t mpu6050_az_mean(void);

/** @brief  pitch 是否可信：校准时 Z 轴没吃到重力时返回 0 */
uint8_t mpu6050_pitch_valid(void);

/** @brief  最近一次采样的加速度合矢量，单位 0.001g（正常应接近 1000，偏离说明样本不可信） */
int16_t mpu6050_mag_mg(void);
/* 诊断用：atan2(ay, az) 算出的另一路俯仰角（0.1°），用来判断敏感轴装对没有 */
int16_t mpu6050_pitch_y_d01(void);

/* ---- 重力向量投影法：不预设敏感轴，用两次姿态测出关节轴 ----
 * 用法：回零完成时调 mpu6050_ref_capture() 记下参考重力向量；
 *       然后把关节转动一个已知角度（例如肩 +25°），调 mpu6050_axis_from_ref()
 *       由两个重力向量的叉乘得到旋转轴；
 *       之后 mpu6050_angle_about_axis_d01() 返回"绕该轴实际转过的角度"（0.1°，
 *       带符号，与关节目标角同一量纲、天然 1:1，不受模块贴装朝向影响）。 */
void    mpu6050_ref_capture(void);
uint8_t mpu6050_axis_from_ref(void);
uint8_t mpu6050_axis_valid(void);
int16_t mpu6050_angle_about_axis_d01(void);

/* 诊断用：最近一次 mpu6050_axis_from_ref() 里 |g_ref × g| 的值。
 * 它就是 sin(两次姿态的夹角)：0.05 约等于 3°，0.42 约等于 25°。
 * 如果这个值很小，说明"回零"和"抬起 25°"这两次记到的重力向量几乎一样。 */
float   mpu6050_axis_cross_mag(void);
/* 回零时那一笔参考向量有没有记上（1=记上了）。 */
uint8_t mpu6050_ref_valid(void);

#endif /* MPU6050_H */
