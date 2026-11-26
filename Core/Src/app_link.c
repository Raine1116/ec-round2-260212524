/**
  ******************************************************************************
  * @file    app_link.c
  * @brief   链路层实现：逐个字节喂解析器，凑出帧就分发
  ******************************************************************************
  */
#include "app_link.h"

#include <string.h>

#include "bsp_usb_cdc.h"
#include "protocol.h"

static app_link_t s_link;
static proto_rx_t s_rx;
static uint32_t   s_now_ms;   /* 由 app_link_tick 维护的时基，1ms 精度够用 */

static void link_reply(uint8_t type, const uint8_t *payload, uint8_t len)
{
  uint8_t frame[PROTO_MAX_PAYLOAD + PROTO_OVERHEAD];
  uint16_t n = proto_build(type, payload, len, frame, (uint16_t)sizeof(frame));

  if (n != 0u)
  {
    (void)bsp_usb_cdc_send(frame, n);  /* 发不出去就算了，心跳/版本不值得重试 */
  }
}

void app_link_init(void)
{
  (void)memset(&s_link, 0, sizeof(s_link));
  proto_rx_reset(&s_rx);
  s_now_ms = 0u;
}

app_link_t *app_link_get(void)
{
  return &s_link;
}

/* ------------------------------ 帧分发 ------------------------------ */
static void link_dispatch(const proto_frame_t *f, uint32_t now_ms)
{
  s_link.rx_frames++;

  switch (f->type)
  {
    case PROTO_MSG_TARGET:
      if (f->len == PROTO_TARGET_LEN)
      {
        s_link.tgt_d01[0] = proto_get_i16(&f->payload[0]);
        s_link.tgt_d01[1] = proto_get_i16(&f->payload[2]);
        s_link.tgt_d01[2] = proto_get_i16(&f->payload[4]);
        s_link.tgt_d01[3] = proto_get_i16(&f->payload[6]);
        s_link.dur_ms     = proto_get_u16(&f->payload[8]);
        s_link.profile    = f->payload[10];
        s_link.has_target = 1u;
        s_link.last_target_ms = now_ms;
        s_link.link_up = 1u;
        s_link.timeout_tgt = 0u;
      }
      break;

    case PROTO_MSG_MODE:
      if (f->len == PROTO_MODE_LEN)
      {
        s_link.mode = f->payload[0];
        s_link.has_mode = 1u;
        s_link.link_up = 1u;
      }
      break;

    case PROTO_MSG_ESTOP:
      if (f->len == PROTO_ESTOP_LEN)
      {
        /* 协议：1 表示急停，0 保留 */
        if (f->payload[0] != 0u)
        {
          s_link.estop = 1u;
          s_link.has_estop = 1u;
        }
        s_link.link_up = 1u;
      }
      break;

    case PROTO_MSG_HEARTBEAT:
      if (f->len == PROTO_HEARTBEAT_LEN)
      {
        /* 原样回发序号 —— 上位机据此判断链路还活着 */
        s_link.hb_seq = f->payload[0];
        s_link.last_hb_ms = now_ms;
        s_link.link_up = 1u;
        s_link.timeout_hb = 0u;
        link_reply(PROTO_MSG_HEARTBEAT, f->payload, PROTO_HEARTBEAT_LEN);
      }
      break;

    case PROTO_MSG_VERSION:
    {
      /* 不管是查询还是应答，设备都回自己的版本（major, minor） */
      uint8_t ver[PROTO_VERSION_LEN];
      ver[0] = APP_LINK_VER_MAJOR;
      ver[1] = APP_LINK_VER_MINOR;
      link_reply(PROTO_MSG_VERSION, ver, PROTO_VERSION_LEN);
      s_link.link_up = 1u;
      break;
    }

    default:
      /* 未知类型：协议没要求回复，直接忽略 */
      break;
  }
}

void app_link_rx(const uint8_t *data, uint32_t len)
{
  proto_frame_t frame;
  uint32_t i;

  if (data == NULL)
  {
    return;
  }

  for (i = 0u; i < len; i++)
  {
    if (proto_rx_push(&s_rx, data[i], &frame) != 0u)
    {
      link_dispatch(&frame, s_now_ms);
    }
  }
}

void app_link_tick(uint32_t now_ms)
{
  s_now_ms = now_ms;

  if (s_link.link_up == 0u)
  {
    return;
  }

  if ((now_ms - s_link.last_target_ms) > APP_LINK_TIMEOUT_MS)
  {
    s_link.timeout_tgt = 1u;
  }

  if ((now_ms - s_link.last_hb_ms) > APP_LINK_TIMEOUT_MS)
  {
    s_link.timeout_hb = 1u;
  }
}
