/**
  ******************************************************************************
  * @file    app_link.h
  * @brief   与上位机的链路层：收帧、分发命令、判超时
  *
  * 分工：
  *   protocol.c  —— 只管字节层（组帧、拆帧、CRC），认不出 HAL
  *   app_link.c  —— 收到帧之后干什么：存目标角、切模式、急停、回心跳、答版本
  *   main.c      —— 真正的执行：拿 app_link 里的命令去驱动机械臂
  *
  * 三者之间只靠结构体传数据，所以将来换 Custom HID 也只是换传输层，
  * 这里一行都不用改（任务书 4.2 要求）。
  ******************************************************************************
  */
#ifndef APP_LINK_H
#define APP_LINK_H

#include <stdint.h>

/** @brief 连续多久没收到目标角/心跳就判超时（任务书：3 秒） */
#define APP_LINK_TIMEOUT_MS   3000u

/** @brief 设备固件版本，0x24 帧答复用（任务书示例：major=0x01, minor=0x00） */
#define APP_LINK_VER_MAJOR    0x01u
#define APP_LINK_VER_MINOR    0x00u

typedef struct
{
  /* ------- 上层（main.c）取走这些命令，取完置 has_xxx = 0 ------- */
  int16_t  tgt_d01[4];      /* 目标角，0.1° */
  uint16_t dur_ms;          /* 运动时长，0 = 按最快走 */
  uint8_t  profile;         /* 0 阶跃 / 1 梯形 / 2 S 曲线 */
  uint8_t  has_target;

  uint8_t  mode;            /* 0 手动 / 1 自动 / 2 回零 / 3 清故障 */
  uint8_t  has_mode;

  uint8_t  estop;           /* 1 = 急停 */
  uint8_t  has_estop;

  /* ---------------------- 链路状态（只读） ---------------------- */
  uint32_t last_target_ms;  /* 最近一次收到 0x20 的时刻 */
  uint32_t last_hb_ms;      /* 最近一次收到 0x23 的时刻 */
  uint8_t  link_up;         /* 收到过至少一帧，才开始判超时 */
  uint8_t  timeout_tgt;     /* 1 = 目标角超时（对应 status bit5） */
  uint8_t  timeout_hb;      /* 1 = 心跳超时（对应 status bit5） */

  /* ------------------------- 统计（答辩用） ------------------------- */
  uint32_t rx_frames;       /* 收到的合法帧数 */
  uint32_t bad_frames;      /* CRC 错/长度非法的帧数 */
  uint32_t hb_seq;          /* 最近一次心跳序号 */
} app_link_t;

/** @brief 上电初始化（清零状态、复位解析器） */
void app_link_init(void);

/**
  * @brief  USB 收到一段字节就喂进来（在 USB 中断里调，只做解析和入队，不阻塞）
  * @param  data 数据
  * @param  len  字节数
  */
void app_link_rx(const uint8_t *data, uint32_t len);

/**
  * @brief  周期调用（1ms 一次即可），负责判超时
  * @param  now_ms 当前毫秒时基
  */
void app_link_tick(uint32_t now_ms);

/** @brief 取链路状态（只读访问） */
app_link_t *app_link_get(void);

#endif /* APP_LINK_H */
