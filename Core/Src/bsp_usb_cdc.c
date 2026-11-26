/**
  ******************************************************************************
  * @file    bsp_usb_cdc.c
  * @brief   USB CDC 发送接口 —— 当前是占位实现（USB 外设还没使能）
  *
  * 等 CubeMX 里把 USB_DEVICE + CDC 类打开、生成代码之后，
  * 只需要把本文件替换/补充成真正的实现：
  *   - bsp_usb_cdc_ready() : 返回 CDC 是否已配置（hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED）
  *   - bsp_usb_cdc_send()  : 拷进自己的静态 buffer，再调 CDC_Transmit_FS()
  *   - 在 CDC_Transmit_FS 的发送完成回调里置位"空闲"
  * 上报模块（app_reporter.c）与协议层（protocol.c）不需要任何改动。
  ******************************************************************************
  */
#include "bsp_usb_cdc.h"

uint8_t bsp_usb_cdc_ready(void)
{
  /* USB 还没使能：一律当作"发不了"。
   * 这样上层逻辑现在就能跑通（数据会被丢弃而不是卡死），
   * 打开 USB 之后行为自动变成"真正上报"。 */
  return 0u;
}

uint8_t bsp_usb_cdc_send(const uint8_t *data, uint16_t len)
{
  (void)data;
  (void)len;
  return 0u;
}

uint32_t bsp_usb_cdc_drop_count(void)
{
  return 0u;
}
