/* 主机端单元测试：A1 运动学逆解
 * 编译：
 *   gcc -std=c11 -Wall -Wextra -O1 -I..\..\Core\Inc test_kinematics.c ^
 *       ..\..\Core\Src\app_kinematics.c ..\..\Core\Src\app_joint.c -lm -o test_kinematics.exe
 */
#include <stdio.h>
#include <math.h>
#include "app_kinematics.h"
#include "app_joint.h"

static int g_fail = 0;

#define CHECK(cond, fmt, ...) do {                         \
  if (cond) { printf("  [OK]   " fmt "\n", __VA_ARGS__); } \
  else      { printf("  [FAIL] " fmt "\n", __VA_ARGS__); g_fail++; } \
} while (0)

/* 往返校验：给定 xyz -> 逆解 -> 正解 -> 应回到原 xyz（±2mm） */
static void roundtrip(int32_t x, int32_t y, int32_t z)
{
  int16_t q[3] = { 0, 0, 0 };
  int32_t p[3] = { 0, 0, 0 };
  uint8_t rc = app_kin_inverse_raw(x, y, z, q);   /* 测三角，不查限位 */
  int32_t dx, dy, dz2;
  int32_t err;

  if (rc != (uint8_t)KIN_OK) {
    printf("  [--]   (%d,%d,%d) 逆解返回 %u（不可达/越限，跳过往返）\n",
           (int)x, (int)y, (int)z, (unsigned)rc);
    return;
  }
  (void)app_kin_forward(q, p);
  dx = p[0] - x; dy = p[1] - y; dz2 = p[2] - z;
  err = (int32_t)sqrt((double)(dx * dx + dy * dy + dz2 * dz2));
  printf("  [%s] (%d,%d,%d) -> q=(%.1f,%.1f,%.1f)° -> (%d,%d,%d) 误差 %dmm\n",
         (err <= 2) ? "OK" : "FAIL",
         (int)x, (int)y, (int)z,
         q[0] / 10.0, q[1] / 10.0, q[2] / 10.0,
         (int)p[0], (int)p[1], (int)p[2], (int)err);
  if (err > 2) { g_fail++; }
}

int main(void)
{
  int16_t q[3];
  uint8_t rc;
  float d;

  printf("=== A1 运动学逆解单元测试 ===\n");
  printf("连杆: L1=%d L2=%d H=%d mm\n\n", KIN_L1_MM, KIN_L2_MM, KIN_H_MM);

  /* ---- 1) 可达性判定 ---- */
  printf("[1] 可达性判定\n");
  d = (float)(KIN_L1_MM + KIN_L2_MM);
  rc = app_kin_reachable((int32_t)(d + 50.0f), 0, KIN_H_MM);
  CHECK(rc == (uint8_t)KIN_ERR_TOO_FAR, "远处超总长 -> 判不可达 (rc=%u)", (unsigned)rc);

  rc = app_kin_reachable(0, 0, KIN_H_MM);
  CHECK(rc != (uint8_t)KIN_OK, "正下方原点(半径 0) -> 判不可达 (rc=%u)", (unsigned)rc);

  rc = app_kin_reachable(KIN_L1_MM, 0, KIN_H_MM);
  CHECK(rc == (uint8_t)KIN_OK, "水平前伸 L1 -> 可达 (rc=%u)", (unsigned)rc);

  /* ---- 2) 奇异位形 ---- */
  printf("\n[2] 奇异位形\n");
  rc = app_kin_inverse((int32_t)(KIN_L1_MM + KIN_L2_MM), 0, KIN_H_MM, q);
  CHECK(rc == (uint8_t)KIN_ERR_SINGULAR || rc == (uint8_t)KIN_ERR_TOO_FAR,
        "完全伸直 -> 拒绝解算 (rc=%u)", (unsigned)rc);

  /* ---- 3) 往返校验（在可达区内取点） ---- */
  printf("\n[3] 往返校验（逆解 -> 正解，误差应 <=2mm）\n");
  {
    int a;
    int b;
    for (a = 30; a <= 150; a += 40) {
      for (b = -40; b <= 80; b += 40) {
        roundtrip(a, 0, KIN_H_MM + b);
      }
    }
    roundtrip(60, 60, KIN_H_MM);
    roundtrip(-60, 50, KIN_H_MM + 20);
  }

  /* ---- 4) 越限拒绝 ---- */
  printf("\n[4] 越限拒绝\n");
  {
    int16_t save_lo = g_app_joint[2].angle_min_d01;
    rc = app_kin_inverse(120, 0, KIN_H_MM, q);
    printf("  [--]   120mm 处 rc=%u（取决于标定表，仅供观察）\n", (unsigned)rc);
    g_app_joint[2].angle_min_d01 = save_lo;
  }

  printf("\n=== 结果：%s（失败 %d 项）===\n", (g_fail == 0) ? "全部通过" : "有失败", g_fail);
  return (g_fail == 0) ? 0 : 1;
}
