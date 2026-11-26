/**
  ******************************************************************************
  * @file    bsp_usb_cdc.c
  * @brief   USB CDC 发送接口 —— CDC 虚拟串口的具体实现
  *
  * 关键点：CDC_Transmit_FS() 只是把"指针"交给 USB 库，并不会拷贝数据。
  * 所以必须自己留一块暂存区，等底层真正发完（TxState 回到 0）才允许写下一帧，
  * 否则会把还没发出去的数据覆盖掉——这是 CDC 上报最常见的丢帧原因。
  ******************************************************************************
  */
#include "bsp_usb_cdc.h"

#include <string.h>

#include "usbd_cdc_if.h"

/* CubeMX 生成的 USB 设备句柄 */
extern USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t s_stage[64];       /* 暂存区：底层发送期间数据必须保持不变 */
static uint8_t s_sending = 0u;    /* 1 = 上一帧还没发完 */

/* ---------------- 接收环形缓冲（中断写、主循环读） ---------------- */
#define CDC_RX_RING_SIZE  256u
static uint8_t s_rx_ring[CDC_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0u;   /* 中断里写 */
static volatile uint16_t s_rx_tail = 0u;   /* 主循环里写 */
static volatile uint32_t s_rx_overflow = 0u;

/* CDC 句柄里的 TxState：0 = 空闲，1 = 正在发 */
static uint8_t cdc_tx_idle(void)
{
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

  if ((hcdc == NULL) || (hcdc->TxState != 0u))
  {
    return 0u;
  }
  return 1u;
}

uint8_t bsp_usb_cdc_ready(void)
{
  /* 只有枚举完成、主机把设备配置起来了才能发数据 */
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)
  {
    return 0u;
  }
  return ((hUsbDeviceFS.pClassData != NULL) ? 1u : 0u);
}

uint8_t bsp_usb_cdc_send(const uint8_t *data, uint16_t len)
{
  if ((data == NULL) || (len == 0u) || (len > (uint16_t)sizeof(s_stage)))
  {
    return 0u;
  }

  /* 上一帧还没发完就直说"发不了"，让上层把数据留在队列里，绝不在这里等 */
  if ((s_sending != 0u) || (cdc_tx_idle() == 0u))
  {
    return 0u;
  }

  memcpy(s_stage, data, (size_t)len);
  s_sending = 1u;

  if (CDC_Transmit_FS(s_stage, len) != USBD_OK)
  {
    s_sending = 0u;
    return 0u;
  }

  /* 发送是异步的，这里就把 s_sending 交给下一次调用去清 */
  s_sending = 0u;
  return 1u;
}

void bsp_usb_cdc_rx_isr(const uint8_t *data, uint32_t len)
{
  uint32_t i;

  if (data == NULL)
  {
    return;
  }

  for (i = 0u; i < len; i++)
  {
    uint16_t next = (uint16_t)((s_rx_head + 1u) % CDC_RX_RING_SIZE);

    if (next == s_rx_tail)
    {
      /* 满了：丢最旧的一个字节，保证新数据进得来，绝不在这里等 */
      s_rx_tail = (uint16_t)((s_rx_tail + 1u) % CDC_RX_RING_SIZE);
      s_rx_overflow++;
    }

    s_rx_ring[s_rx_head] = data[i];
    s_rx_head = next;
  }
}

uint32_t bsp_usb_cdc_read(uint8_t *out, uint32_t max_len)
{
  uint32_t n = 0u;

  if (out == NULL)
  {
    return 0u;
  }

  while ((n < max_len) && (s_rx_tail != s_rx_head))
  {
    out[n] = s_rx_ring[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) % CDC_RX_RING_SIZE);
    n++;
  }

  return n;
}

uint32_t bsp_usb_cdc_rx_overflow(void)
{
  return s_rx_overflow;
}

uint32_t bsp_usb_cdc_drop_count(void)
{
  /* 丢弃统计放在 app_reporter 里做（那是唯一知道"应该发多少"的地方），
   * 这一层只负责"发得进去 / 发不进去"。 */
  return 0u;
}
