/**
  ******************************************************************************
  * @file    test_protocol.c
  * @brief   协议层单元测试 —— 在 PC 上用 gcc 直接编译运行，不依赖任何硬件
  *
  * 编译：gcc -std=c17 -Wall -Wextra -I../../Core/Inc test_protocol.c ../../Core/Src/protocol.c -o test_protocol.exe
  *
  * 测试基准全部来自《电控二轮考核任务书》附件一第 8 节"示例帧"，
  * 也就是评审会拿上位机真实发/收的那几个字节。逐字节对上了，说明协议实现没跑偏。
  ******************************************************************************
  */
#include <stdio.h>
#include <string.h>

#include "protocol.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(int cond, const char *what)
{
  if (cond)
  {
    g_pass++;
  }
  else
  {
    g_fail++;
    printf("  [FAIL] %s\n", what);
  }
}

/* 逐字节比较，失败时打印期望与实际 */
static void check_bytes(const uint8_t *got, const uint8_t *want, int n, const char *what)
{
  int ok = 1;

  for (int i = 0; i < n; i++)
  {
    if (got[i] != want[i])
    {
      ok = 0;
      break;
    }
  }

  if (!ok)
  {
    g_fail++;
    printf("  [FAIL] %s\n    期望:", what);
    for (int i = 0; i < n; i++) { printf(" %02X", want[i]); }
    printf("\n    实际:");
    for (int i = 0; i < n; i++) { printf(" %02X", got[i]); }
    printf("\n");
  }
  else
  {
    g_pass++;
  }
}

/* ---------------- 任务书里 5 个示例帧（纯字节写死） ---------------- */
static const uint8_t SAMPLE_STATUS[] = {
  0xA5, 0x10, 0x13,
  0x84, 0x03, 0x78, 0x05, 0xB0, 0x04, 0x2C, 0x01,   /* q1~q4 act */
  0x84, 0x03, 0x78, 0x05, 0xB0, 0x04, 0x2C, 0x01,   /* q1~q4 tgt */
  0x7B, 0x00,                                        /* pitch 12.3° */
  0x01,                                              /* status */
  0xA8
};

static const uint8_t SAMPLE_TARGET[] = {
  0xA5, 0x20, 0x0B,
  0x84, 0x03, 0x78, 0x05, 0xB0, 0x04, 0x2C, 0x01,
  0xF4, 0x01,                                        /* duration 500ms */
  0x02,                                              /* profile S 曲线 */
  0xAB
};

static const uint8_t SAMPLE_MODE[]  = { 0xA5, 0x21, 0x01, 0x02, 0x82 };
static const uint8_t SAMPLE_ESTOP[] = { 0xA5, 0x22, 0x01, 0x01, 0x36 };
static const uint8_t SAMPLE_VER[]   = { 0xA5, 0x24, 0x02, 0x01, 0x00, 0x4B };

int main(void)
{
  uint8_t buf[64];
  proto_rx_t rx;
  proto_frame_t fr;

  printf("===== 协议层单元测试 =====\n");

  /* 1. CRC8 对整帧（不含末字节）算出来必须等于示例帧的最后一个字节 */
  printf("1) CRC8 与示例帧一致\n");
  check(proto_crc8(SAMPLE_STATUS, sizeof(SAMPLE_STATUS) - 1u) == 0xA8u, "状态帧 CRC = 0xA8");
  check(proto_crc8(SAMPLE_TARGET, sizeof(SAMPLE_TARGET) - 1u) == 0xABu, "目标帧 CRC = 0xAB");
  check(proto_crc8(SAMPLE_MODE,   sizeof(SAMPLE_MODE)   - 1u) == 0x82u, "模式帧 CRC = 0x82");
  check(proto_crc8(SAMPLE_ESTOP,  sizeof(SAMPLE_ESTOP)  - 1u) == 0x36u, "急停帧 CRC = 0x36");
  check(proto_crc8(SAMPLE_VER,    sizeof(SAMPLE_VER)    - 1u) == 0x4Bu, "版本帧 CRC = 0x4B");

  /* 2. 组帧：把字段填成示例帧的值，产出的字节必须与示例帧完全一致 */
  printf("2) 组帧与示例帧逐字节一致\n");

  memset(buf, 0, sizeof(buf));
  proto_put_i16(&buf[0],  900);   /* 底座 90.0°  */
  proto_put_i16(&buf[2], 1400);   /* 肩 140.0°   */
  proto_put_i16(&buf[4], 1200);   /* 肘 120.0°   */
  proto_put_i16(&buf[6],  300);   /* 夹爪 30.0°  */
  proto_put_i16(&buf[8],  900);
  proto_put_i16(&buf[10], 1400);
  proto_put_i16(&buf[12], 1200);
  proto_put_i16(&buf[14], 300);
  proto_put_i16(&buf[16], 123);   /* 俯仰 12.3°  */
  buf[18] = 0x01u;
  check(proto_build(PROTO_MSG_STATUS, buf, PROTO_STATUS_LEN, buf + 32, 32) == sizeof(SAMPLE_STATUS),
        "状态帧长度 23");
  check_bytes(buf + 32, SAMPLE_STATUS, sizeof(SAMPLE_STATUS), "状态帧内容");

  memset(buf, 0, sizeof(buf));
  proto_put_i16(&buf[0],  900);
  proto_put_i16(&buf[2], 1400);
  proto_put_i16(&buf[4], 1200);
  proto_put_i16(&buf[6],  300);
  proto_put_u16(&buf[8],  500);   /* 500ms 到位 */
  buf[10] = PROTO_PROFILE_SCURVE;
  check(proto_build(PROTO_MSG_TARGET, buf, PROTO_TARGET_LEN, buf + 32, 32) == sizeof(SAMPLE_TARGET),
        "目标帧长度 15");
  check_bytes(buf + 32, SAMPLE_TARGET, sizeof(SAMPLE_TARGET), "目标帧内容");

  buf[0] = PROTO_MODE_HOME;   /* 任务书示例帧的载荷就是 0x02（回零） */
  check(proto_build(PROTO_MSG_MODE, buf, 1u, buf + 32, 32) == sizeof(SAMPLE_MODE), "模式帧长度 5");
  check_bytes(buf + 32, SAMPLE_MODE, sizeof(SAMPLE_MODE), "模式帧内容");

  buf[0] = 0x01u;
  check(proto_build(PROTO_MSG_ESTOP, buf, 1u, buf + 32, 32) == sizeof(SAMPLE_ESTOP), "急停帧长度 5");
  check_bytes(buf + 32, SAMPLE_ESTOP, sizeof(SAMPLE_ESTOP), "急停帧内容");

  buf[0] = 0x01u;
  buf[1] = 0x00u;
  check(proto_build(PROTO_MSG_VERSION, buf, 2u, buf + 32, 32) == sizeof(SAMPLE_VER), "版本帧长度 6");
  check_bytes(buf + 32, SAMPLE_VER, sizeof(SAMPLE_VER), "版本帧内容");

  /* 3. 解析：一个字节一个字节喂，CRC 正确就应当吐出完整帧 */
  printf("3) 逐字节解析\n");
  proto_rx_reset(&rx);
  int got = 0;
  for (unsigned i = 0; i < sizeof(SAMPLE_TARGET); i++)
  {
    if (proto_rx_push(&rx, SAMPLE_TARGET[i], &fr)) { got = 1; }
  }
  check(got == 1, "喂完目标帧能解析出来");
  check(fr.type == PROTO_MSG_TARGET, "类型 = 0x20");
  check(fr.len == PROTO_TARGET_LEN, "长度 = 11");
  check(proto_get_i16(fr.payload) == 900, "q1 目标 = 90.0°");
  check(proto_get_u16(&fr.payload[8]) == 500, "duration = 500ms");
  check(fr.payload[10] == PROTO_PROFILE_SCURVE, "profile = S 曲线");

  /* 4. 前导垃圾字节 + 帧（模拟上位机连上时先收到半截数据） */
  printf("4) 前导垃圾字节后仍能同步\n");
  proto_rx_reset(&rx);
  got = 0;
  proto_rx_push(&rx, 0x00u, &fr);
  proto_rx_push(&rx, 0xA5u, &fr);   /* 假的帧头，后面凑不成合法帧 */
  proto_rx_push(&rx, 0x11u, &fr);
  for (unsigned i = 0; i < sizeof(SAMPLE_MODE); i++)
  {
    if (proto_rx_push(&rx, SAMPLE_MODE[i], &fr)) { got = 1; }
  }
  check(got == 1, "跳过假帧头后解析出模式帧");
  check(fr.type == PROTO_MSG_MODE, "类型 = 0x21");

  /* 5. CRC 错帧必须被丢掉，且不能影响紧随其后的好帧 */
  printf("5) 坏帧丢弃后不影响后续好帧\n");
  proto_rx_reset(&rx);
  got = 0;
  for (unsigned i = 0; i < sizeof(SAMPLE_ESTOP); i++)
  {
    uint8_t b = SAMPLE_ESTOP[i];
    if (i == 2u) { b ^= 0xFFu; }     /* 破坏长度以外的字节，制造 CRC 错 */
    if (proto_rx_push(&rx, b, &fr)) { got++; }
  }
  check(got == 0, "坏帧不产生输出");
  for (unsigned i = 0; i < sizeof(SAMPLE_VER); i++)
  {
    if (proto_rx_push(&rx, SAMPLE_VER[i], &fr)) { got++; }
  }
  check(got == 1, "紧随其后的版本帧仍能解出");
  check(fr.type == PROTO_MSG_VERSION, "类型 = 0x24");

  /* 6. Custom HID：64 字节报告，帧在前、余位补 0 */
  printf("6) HID 64 字节报告（帧 + 补零）\n");
  proto_rx_reset(&rx);
  got = 0;
  for (int i = 0; i < 64; i++)
  {
    uint8_t b = (i < (int)sizeof(SAMPLE_TARGET)) ? SAMPLE_TARGET[i] : 0x00u;
    if (proto_rx_push(&rx, b, &fr)) { got++; }
  }
  check(got == 1, "补零报告只解析出 1 帧");
  check(fr.type == PROTO_MSG_TARGET, "类型 = 0x20");

  /* 7. 长度非法（>19）时必须丢弃而不是越界写 */
  printf("7) 非法长度不会越界\n");
  proto_rx_reset(&rx);
  got = 0;
  proto_rx_push(&rx, 0xA5u, &fr);
  proto_rx_push(&rx, 0x10u, &fr);
  proto_rx_push(&rx, 0xF0u, &fr);   /* 长度 240，远超载荷上限 */
  for (int i = 0; i < 30; i++)
  {
    if (proto_rx_push(&rx, (uint8_t)i, &fr)) { got++; }
  }
  check(got == 0, "非法长度不产生帧");
  check(rx.cnt <= PROTO_RX_BUF_SIZE, "缓冲区未溢出");

  printf("\n===== 通过 %d 项，失败 %d 项 =====\n", g_pass, g_fail);
  return (g_fail == 0) ? 0 : 1;
}
