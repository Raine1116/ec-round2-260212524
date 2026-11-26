/**
  ******************************************************************************
  * @file    app_reporter.c
  * @brief   状态上报调度（T5a）
  *
  * 三条硬指标，全部体现在这个文件里：
  *  1. 20~50Hz 定长二进制帧 —— 25ms 一帧，帧长固定 23 字节（走 CDC 时）
  *  2. 发送缓冲满时丢最旧的 —— 环形队列，写不下就把最老的字节挤掉
  *  3. 不阻塞控制节拍 —— 组帧只是内存拷贝，真正的 USB 发送在 flush 里"尽力而为"，
  *     发不出去就直接返回，绝不等待
  ******************************************************************************
  */
#include "app_reporter.h"

#include <string.h>

#include "protocol.h"
#include "bsp_usb_cdc.h"

/* 40Hz：任务书要求 20~50Hz，取中间值，
 * 既留出余量（上位机能接住）又不至于把 200Hz 的插补循环拖慢。 */
#define REPORT_PERIOD_MS   25u

/* 队列 512 字节 ≈ 22 帧，够 USB 卡顿 0.5 秒不丢数据 */
#define TX_RING_SIZE       512u

static uint8_t  s_ring[TX_RING_SIZE];
static uint16_t s_head;            /* 写指针（下一个要写的下标） */
static uint16_t s_tail;            /* 读指针（下一个要发的下标） */
static uint16_t s_count;           /* 队列里现有字节数 */

static uint32_t s_next_ms;         /* 下一次该上报的时刻 */
static uint32_t s_frames;          /* 已排队的帧数 */
static uint32_t s_dropped;         /* 因队列满丢弃的字节数 */
static uint8_t  s_started;         /* 是否已经定过第一次上报时刻 */

/* 往队列里写 n 字节；空间不够就丢最旧的字节 */
static void ring_write(const uint8_t *data, uint16_t n)
{
  for (uint16_t i = 0u; i < n; i++)
  {
    if (s_count >= (uint16_t)TX_RING_SIZE)
    {
      /* 队列满：把最旧的一个字节挤掉（任务书：发送缓冲满时丢弃最旧数据） */
      s_tail = (uint16_t)((s_tail + 1u) % TX_RING_SIZE);
      s_count--;
      s_dropped++;
    }

    s_ring[s_head] = data[i];
    s_head = (uint16_t)((s_head + 1u) % TX_RING_SIZE);
    s_count++;
  }
}

/* 从队列里取 n 字节到 dst（调用前必须保证 s_count >= n） */
static void ring_read(uint8_t *dst, uint16_t n)
{
  for (uint16_t i = 0u; i < n; i++)
  {
    dst[i] = s_ring[s_tail];
    s_tail = (uint16_t)((s_tail + 1u) % TX_RING_SIZE);
    s_count--;
  }
}

void app_reporter_init(void)
{
  s_head    = 0u;
  s_tail    = 0u;
  s_count   = 0u;
  s_next_ms = 0u;
  s_frames  = 0u;
  s_dropped = 0u;
  s_started = 0u;
}

void app_reporter_report(uint32_t now_ms,
                         const int16_t act_d01[4],
                         const int16_t tgt_d01[4],
                         int16_t pitch_d01,
                         uint8_t status)
{
  uint8_t payload[PROTO_STATUS_LEN];
  uint8_t frame[PROTO_OVERHEAD + PROTO_STATUS_LEN];
  uint16_t len;

  if (act_d01 == NULL || tgt_d01 == NULL)
  {
    return;
  }

  if (s_started == 0u)
  {
    s_next_ms = now_ms;            /* 第一次调用立刻发一帧，不用等满 25ms */
    s_started = 1u;
  }

  if ((int32_t)(now_ms - s_next_ms) < 0)
  {
    return;                        /* 还没到下一帧的时刻 */
  }
  s_next_ms += REPORT_PERIOD_MS;

  /* 若因为长时间阻塞错过了好几拍，直接对齐到当前时刻，避免"补发洪水" */
  if ((int32_t)(now_ms - s_next_ms) > 0)
  {
    s_next_ms = now_ms + REPORT_PERIOD_MS;
  }

  /* 按任务书附件一 4.1 的偏移逐字段填，全部小端 */
  for (uint8_t i = 0u; i < 4u; i++)
  {
    proto_put_i16(&payload[i * 2u],        act_d01[i]);
    proto_put_i16(&payload[8u + i * 2u],   tgt_d01[i]);
  }
  proto_put_i16(&payload[16], pitch_d01);
  payload[18] = status;

  len = proto_build(PROTO_MSG_STATUS, payload, PROTO_STATUS_LEN, frame, (uint16_t)sizeof(frame));
  if (len == 0u)
  {
    return;
  }

  ring_write(frame, len);
  s_frames++;
}

void app_reporter_flush(void)
{
  uint8_t chunk[64];
  uint16_t n;

  if (s_count == 0u)
  {
    return;
  }

  /* USB 没枚举就别试，数据留在队列里 */
  if (bsp_usb_cdc_ready() == 0u)
  {
    return;
  }

  /* 一次最多发一帧多一点，发不出去就停手，把剩余数据留给下一轮。
   * 这里刻意不做 while 死循环——控制节拍优先。 */
  n = (s_count > (uint16_t)sizeof(chunk)) ? (uint16_t)sizeof(chunk) : s_count;
  ring_read(chunk, n);

  if (bsp_usb_cdc_send(chunk, n) == 0u)
  {
    /* 底层忙：把刚取出来的数据放回队尾，等下一轮再发 */
    ring_write(chunk, n);
  }
}

uint32_t app_reporter_frames(void)
{
  return s_frames;
}

uint32_t app_reporter_dropped(void)
{
  return s_dropped;
}
