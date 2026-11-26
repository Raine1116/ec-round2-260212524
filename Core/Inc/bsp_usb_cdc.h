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

/**
  * @brief  USB 中断里调用：把收到的字节塞进接收环形缓冲
  * @note   中断里只做"搬字节"，解析放在主循环，绝不能在这里解析或发送。
  */
void bsp_usb_cdc_rx_isr(const uint8_t *data, uint32_t len);

/**
  * @brief  主循环调用：取出一段收到的字节
  * @retval 实际取到的字节数，0 表示没有新数据
  */
uint32_t bsp_usb_cdc_read(uint8_t *out, uint32_t max_len);

/** @brief  接收缓冲满导致丢弃的字节数 */
uint32_t bsp_usb_cdc_rx_overflow(void);

#endif /* BSP_USB_CDC_H */
