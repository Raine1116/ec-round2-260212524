/**
  ******************************************************************************
  * @file    app_reporter.h
  * @brief   状态上报调度（T5a）—— 定长二进制帧、20~50Hz、缓冲满丢最旧、绝不阻塞
  ******************************************************************************
  */
#ifndef APP_REPORTER_H
#define APP_REPORTER_H

#include <stdint.h>

/** @brief  清空发送队列与统计量 */
void app_reporter_init(void);

/**
  * @brief  按固定周期把一帧状态上报排进发送队列（非阻塞，立即返回）
  * @param  now_ms   当前毫秒时基（HAL_GetTick）
  * @param  act_d01  四轴实际角度，0.1°
  * @param  tgt_d01  四轴目标角度，0.1°
  * @param  pitch_d01 实测俯仰角，0.1°
  * @param  status    状态位（PROTO_ST_* 的组合）
  * @note   只有到了上报周期才真正组帧；周期是 25ms（40Hz），落在任务书要求的 20~50Hz 中间。
  */
void app_reporter_report(uint32_t now_ms,
                         const int16_t act_d01[4],
                         const int16_t tgt_d01[4],
                         int16_t pitch_d01,
                         uint8_t status);

/**
  * @brief  把队列里的数据尽量发出去（每个主循环调一次即可，不阻塞）
  * @note   USB 没枚举、或上层发送接口忙时直接返回，数据留在队列里下次再发。
  */
void app_reporter_flush(void);

/** @brief  已成功排队的帧数（用于"连续 10 分钟无丢帧"的验收） */
uint32_t app_reporter_frames(void);

/** @brief  因队列满被丢弃的字节数（正常情况下应保持 0） */
uint32_t app_reporter_dropped(void);

#endif /* APP_REPORTER_H */
