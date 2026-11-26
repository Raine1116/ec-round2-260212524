/**
  ******************************************************************************
  * @file    protocol.h
  * @brief   上位机通讯协议 V1.0 —— 编解码层（与传输层完全无关）
  *
  * 这一层只认识"帧"，不认识"串口"也不认识"USB"。
  * CDC 是变长字节流、Custom HID 是 64 字节定长报告，两者都调用同一组函数，
  * 所以协议代码只有这一份（任务书 4.2 "解析代码只能写一份"）。
  ******************************************************************************
  */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------- 帧结构常量 ---------------------------- */
/* 帧 = 帧头(A5) | 类型(1) | 载荷长度(1) | 载荷(N) | CRC8(1) */
#define PROTO_SOF            0xA5u
#define PROTO_HEAD_LEN       3u        /* 帧头 + 类型 + 长度 */
#define PROTO_OVERHEAD       4u        /* 上面的 3 字节 + 末尾 1 字节 CRC */

/* 载荷最长的是状态上报（19 字节），缓冲区按它定，再留出重新同步的余量 */
#define PROTO_MAX_PAYLOAD    19u
#define PROTO_RX_BUF_SIZE    32u

/* ---------------------------- 消息类型 ---------------------------- */
#define PROTO_MSG_STATUS     0x10u     /* 设备 -> 上位机，20~50Hz */
#define PROTO_MSG_TARGET     0x20u     /* 上位机 -> 设备，按需 */
#define PROTO_MSG_MODE       0x21u     /* 上位机 -> 设备，事件触发 */
#define PROTO_MSG_ESTOP      0x22u     /* 上位机 -> 设备，事件触发 */
#define PROTO_MSG_HEARTBEAT  0x23u     /* 双向，1Hz */
#define PROTO_MSG_VERSION    0x24u     /* 双向，连接时一次 */

/* ---------------------------- 载荷长度 ---------------------------- */
#define PROTO_STATUS_LEN     19u
#define PROTO_TARGET_LEN     11u
#define PROTO_MODE_LEN       1u
#define PROTO_ESTOP_LEN      1u
#define PROTO_HEARTBEAT_LEN  1u
#define PROTO_VERSION_LEN    2u

/* ------------------------- 状态帧 status 位 ------------------------- */
#define PROTO_ST_AUTO        0x01u     /* bit0：0 手动，1 自动 */
#define PROTO_ST_HOMING      0x02u     /* bit1：正在回零 */
#define PROTO_ST_FAULT       0x04u     /* bit2：故障态 */
#define PROTO_ST_MOVING      0x08u     /* bit3：正在运动 */
#define PROTO_ST_IMU_FAIL    0x10u     /* bit4：I²C 传感器失效 */
#define PROTO_ST_TIMEOUT     0x20u     /* bit5：指令超时 */

/* ------------------------- 0x20 的速度曲线 ------------------------- */
#define PROTO_PROFILE_STEP   0u        /* 阶跃 */
#define PROTO_PROFILE_TRAP   1u        /* 梯形 */
#define PROTO_PROFILE_SCURVE 2u        /* S 曲线 */

/* ------------------------- 0x21 的模式定义 ------------------------- */
#define PROTO_MODE_MANUAL    0u
#define PROTO_MODE_AUTO      1u
#define PROTO_MODE_HOME      2u
#define PROTO_MODE_CLEAR     3u        /* 清除故障 */

/* ---------------------------- CRC8 ---------------------------- */
/**
  * @brief  CRC8：多项式 0x07，初值 0x00，不反射，输出不异或
  * @param  buf 待校验数据
  * @param  len 字节数
  */
uint8_t proto_crc8(const uint8_t *buf, uint16_t len);

/* ------------------------ 小端读写辅助宏 ------------------------ */
int16_t  proto_get_i16(const uint8_t *p);
uint16_t proto_get_u16(const uint8_t *p);
void     proto_put_i16(uint8_t *p, int16_t v);
void     proto_put_u16(uint8_t *p, uint16_t v);

/**
  * @brief  组装一帧
  * @param  type    消息类型
  * @param  payload 载荷（可为 NULL，此时 len 必须为 0）
  * @param  len     载荷字节数
  * @param  out     输出缓冲
  * @param  out_cap 输出缓冲容量
  * @retval 写入的字节数；载荷过长或缓冲不足时返回 0
  */
uint16_t proto_build(uint8_t type, const uint8_t *payload, uint8_t len,
                     uint8_t *out, uint16_t out_cap);

/* ---------------------------- 接收解析 ---------------------------- */
typedef struct
{
  uint8_t type;
  uint8_t len;
  uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_frame_t;

typedef struct
{
  uint8_t buf[PROTO_RX_BUF_SIZE];
  uint8_t cnt;
} proto_rx_t;

void    proto_rx_reset(proto_rx_t *rx);

/**
  * @brief  往解析器里喂一个字节；凑出一个 CRC 正确的完整帧就通过 out 返回
  * @retval 1 = 取到一帧，0 = 还没凑够
  * @note   CRC 错或长度非法时只丢 1 个字节后重新找帧头，
  *         这样"帧中间恰好有个 0xA5"的情况也不会把后面所有帧一起丢掉。
  */
uint8_t proto_rx_push(proto_rx_t *rx, uint8_t byte, proto_frame_t *out);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_H */
