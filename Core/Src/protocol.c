/**
  ******************************************************************************
  * @file    protocol.c
  * @brief   上位机通讯协议 V1.0 —— 编解码实现
  *
  * 设计要点：
  *  1. 本文件不 include 任何 HAL 头、不碰任何外设，纯字节运算，
  *     所以既能编进固件，也能用 PC 上的 gcc 单独跑单元测试。
  *  2. 所有多字节字段一律小端，角度一律 0.1° 的 int16（900 表示 90.0°）。
  ******************************************************************************
  */
#include "protocol.h"

#include <string.h>

/* ------------------------------ CRC8 ------------------------------ */
uint8_t proto_crc8(const uint8_t *buf, uint16_t len)
{
  uint8_t crc = 0x00u;

  while (len-- > 0u)
  {
    crc ^= *buf++;

    for (uint8_t i = 0u; i < 8u; i++)
    {
      /* 最高位为 1 就先异或 0x07 再左移；否则只左移。
       * 用条件表达式而不是分支表，是为了在 Cortex-M3 上少占 flash，
       * 而 19 字节的帧算一次不到 1µs，性能不是瓶颈。 */
      crc = ((crc & 0x80u) != 0u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
    }
  }

  return crc;
}

/* --------------------------- 小端读写 --------------------------- */
int16_t proto_get_i16(const uint8_t *p)
{
  return (int16_t)(((uint16_t)p[0]) | ((uint16_t)p[1] << 8));
}

uint16_t proto_get_u16(const uint8_t *p)
{
  return (uint16_t)(((uint16_t)p[0]) | ((uint16_t)p[1] << 8));
}

void proto_put_i16(uint8_t *p, int16_t v)
{
  uint16_t u = (uint16_t)v;
  p[0] = (uint8_t)(u & 0xFFu);
  p[1] = (uint8_t)((u >> 8) & 0xFFu);
}

void proto_put_u16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

/* ---------------------------- 组帧 ---------------------------- */
uint16_t proto_build(uint8_t type, const uint8_t *payload, uint8_t len,
                     uint8_t *out, uint16_t out_cap)
{
  uint16_t total;

  if (len > PROTO_MAX_PAYLOAD)
  {
    return 0u;
  }

  total = (uint16_t)PROTO_OVERHEAD + (uint16_t)len;
  if ((out == NULL) || (out_cap < total))
  {
    return 0u;
  }

  out[0] = PROTO_SOF;
  out[1] = type;
  out[2] = len;

  if ((len > 0u) && (payload != NULL))
  {
    memcpy(&out[3], payload, (size_t)len);
  }

  /* CRC 覆盖从帧头到载荷末尾（下标 0 ~ 3+N-1），不含 CRC 自身 */
  out[3u + len] = proto_crc8(out, (uint16_t)(PROTO_HEAD_LEN + (uint16_t)len));

  return total;
}

/* ---------------------------- 解析 ---------------------------- */
void proto_rx_reset(proto_rx_t *rx)
{
  rx->cnt = 0u;
}

/* 丢掉缓冲区最前面 n 个字节，后面的往前挪 */
static void proto_drop_front(proto_rx_t *rx, uint8_t n)
{
  if (n >= rx->cnt)
  {
    rx->cnt = 0u;
    return;
  }

  memmove(&rx->buf[0], &rx->buf[n], (size_t)(rx->cnt - n));
  rx->cnt = (uint8_t)(rx->cnt - n);
}

uint8_t proto_rx_push(proto_rx_t *rx, uint8_t byte, proto_frame_t *out)
{
  /* 缓冲区满时丢最旧的 1 个字节：坏帧不能把后面的好帧一起堵死 */
  if (rx->cnt >= (uint8_t)PROTO_RX_BUF_SIZE)
  {
    proto_drop_front(rx, 1u);
  }
  rx->buf[rx->cnt++] = byte;

  for (;;)
  {
    uint8_t  len;
    uint16_t total;
    uint8_t  crc;

    /* 至少要凑够"帧头+类型+长度"才能判断这一帧有多长 */
    if (rx->cnt < (uint8_t)PROTO_HEAD_LEN)
    {
      return 0u;
    }

    if (rx->buf[0] != PROTO_SOF)
    {
      proto_drop_front(rx, 1u);
      continue;
    }

    len = rx->buf[2];
    if (len > PROTO_MAX_PAYLOAD)
    {
      /* 长度字段明显不对，说明这个 A5 是数据里的巧合，丢弃后重新找帧头 */
      proto_drop_front(rx, 1u);
      continue;
    }

    total = (uint16_t)PROTO_OVERHEAD + (uint16_t)len;
    if (rx->cnt < (uint8_t)total)
    {
      return 0u;                   /* 还没收全，等下一个字节 */
    }

    crc = proto_crc8(rx->buf, (uint16_t)(PROTO_HEAD_LEN + (uint16_t)len));
    if (crc == rx->buf[3u + len])
    {
      out->type = rx->buf[1];
      out->len  = len;
      if (len > 0u)
      {
        memcpy(out->payload, &rx->buf[3], (size_t)len);
      }
      proto_drop_front(rx, (uint8_t)total);
      return 1u;
    }

    /* CRC 错：只丢 1 字节，后面的字节还有机会组成新帧 */
    proto_drop_front(rx, 1u);
  }
}
