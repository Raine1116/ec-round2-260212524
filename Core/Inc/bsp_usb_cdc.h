/**
  ******************************************************************************
  * @file    bsp_usb_cdc.h
  * @brief   USB CDC 发送接口（传输层抽象）
  *
  * 上报模块只认这三个函数，不关心底下是 CDC 还是 Custom HID，
  * 也不关心是不是真的接了 USB。这样协议与上报逻辑可以脱离 USB 单独写、单独测。
  ******************************************************************************
  */
#ifndef BSP_USB_CDC_H
#define BSP_USB_CDC_H

#include <stdint.h>

/** @brief  USB 是否已枚举、可以发数据（1 = 可以） */
uint8_t bsp_usb_cdc_ready(void);

/**
  * @brief  发送一段数据（非阻塞）
  * @retval 1 = 已排入发送队列，0 = 暂时发不了（调用方应保留数据稍后重试）
  * @note   实现里必须"拷进自己的缓冲"，不能只存指针——
  *         因为 USB 的传输是异步的，等真正发出去时调用方的 buffer 可能已经改了。
  */
uint8_t bsp_usb_cdc_send(const uint8_t *data, uint16_t len);

/** @brief  因为底层忙而被丢弃的字节数（用于答辩时证明"不阻塞控制节拍"） */
uint32_t bsp_usb_cdc_drop_count(void);

#endif /* BSP_USB_CDC_H */
