#include <math.h>
#include <stdio.h>

#include "arm_base_cal.h"

/* 2026-12-04 实测标定表（与 arm_base_cal.c 的 s_lut 一一对应）。
 *
 * 这里存的是**平移后**的 raw'，不是传感器直接输出的 raw。
 * 原因：真实行程两端在 raw 308.1 和 342.8，跨过 0/360 接缝，
 * 直接按原始 raw 取“相邻中点”会算出 176.55（应是 356.55），全错。
 * 平移 17.2° 之后整段变成 [0, 325.3] 的连续区间，中点、单调性
 * 都能按普通直线算。
 *
 * raw_in = raw' − 17.2（模 360） */
#define TEST_RAW_OFFSET 17.2f

typedef struct
{
  float raw_shifted;
  float mech;
} test_point_t;

static const test_point_t points[] =
{
  {   0.0f,  155.0f },   /* 正向机械硬限位（原始 raw 342.8） */
  {  27.5f,  135.0f },
  {  66.8f,   90.0f },
  { 120.2f,   45.0f },
  { 166.4f,    0.0f },   /* 标定原点（原始 raw 149.2） */
  { 213.1f,  -45.0f },
  { 254.9f,  -90.0f },
  { 306.0f, -135.0f },
  { 325.3f, -148.0f }    /* 负向机械硬限位（原始 raw 308.1） */
};

static int g_pass;
static int g_fail;

static float norm360(float a)
{
  while (a < 0.0f)
  {
    a += 360.0f;
  }
  while (a >= 360.0f)
  {
    a -= 360.0f;
  }
  return a;
}

/* 平移坐标 → 传感器实际会给出的原始 raw */
static float to_raw_in(float shifted)
{
  return norm360(shifted - TEST_RAW_OFFSET);
}

/* 直接按平移坐标查，绕开“再减回去”的往返误差 */
static float deg_at_shifted(float shifted)
{
  return arm_base_raw_to_deg(to_raw_in(shifted));
}

static void check_close(float actual, float expected, const char *name)
{
  if (fabsf(actual - expected) <= 0.01f)
  {
    g_pass++;
    printf("  [PASS] %s\n", name);
  }
  else
  {
    g_fail++;
    printf("  [FAIL] %s: actual %.6f, expected %.6f\n",
           name, actual, expected);
  }
}

static void check(int cond, const char *name)
{
  if (cond)
  {
    g_pass++;
    printf("  [PASS] %s\n", name);
  }
  else
  {
    g_fail++;
    printf("  [FAIL] %s\n", name);
  }
}

int main(void)
{
  const unsigned int n = (unsigned int)(sizeof(points) / sizeof(points[0]));
  unsigned int i;
  float prev;
  int monotonic = 1;

  /* ① 九个节点必须精确落在实测值上 */
  for (i = 0u; i < n; i++)
  {
    check_close(deg_at_shifted(points[i].raw_shifted), points[i].mech,
                "LUT node");
  }

  /* ② 节点之间是直线（分段线性插值） */
  for (i = 1u; i < n; i++)
  {
    const float mid_raw = 0.5f * (points[i - 1u].raw_shifted + points[i].raw_shifted);
    const float mid_mech = 0.5f * (points[i - 1u].mech + points[i].mech);
    check_close(deg_at_shifted(mid_raw), mid_mech, "linear midpoint");
  }

  /* ③ 整个行程内必须单调递减：raw 转得越多，机械角越小。
   *    从正向限位（raw'=0）扫到负向限位（raw'=325.3）。 */
  prev = deg_at_shifted(0.0f);
  for (float s = 0.0f; s <= 325.3f; s += 0.25f)
  {
    const float now = deg_at_shifted(s);
    if (now > prev + 0.0001f)
    {
      monotonic = 0;
      break;
    }
    prev = now;
  }
  check(monotonic, "monotonic across full travel");

  /* ④ 两端外推：超出硬限位继续给角度（方向不反），不崩成常数 */
  check(deg_at_shifted(-5.0f) > 155.0f, "positive overshoot keeps growing");
  check(deg_at_shifted(330.0f) < -148.0f, "negative overshoot keeps shrinking");

  /* ⑤ 0/360 接缝必须连续：传感器原始值 359.9 与 0.1 相差不到 0.25° */
  {
    const float a = arm_base_raw_to_deg(359.9f);
    const float b = arm_base_raw_to_deg(0.1f);
    printf("  seam: raw 359.9 -> %.3f, raw 0.1 -> %.3f\n", a, b);
    check(fabsf(a - b) < 0.25f, "seam continuous across 0/360");
  }

  /* ⑥ 环绕等价性：同一物理方向的三种写法必须一致 */
  check_close(arm_base_raw_to_deg(-1.0f), arm_base_raw_to_deg(359.0f),
              "negative raw wraps to 359");
  check_close(arm_base_raw_to_deg(361.0f), arm_base_raw_to_deg(1.0f),
              "raw above 360 wraps to 1");
  check_close(arm_base_raw_to_deg(360.0f), arm_base_raw_to_deg(0.0f),
              "360 wraps to 0");

  /* ⑦ 死区：raw 落在 (325.3, 360) 这一段是机械行程之外的空白
   *    （正向限位到负向限位之间的那段不可能走到的环上区域）。
   *    这里只要求结果低于软限位 −145，即系统一定能看出越界。 */
  check(deg_at_shifted(340.0f) < -145.0f, "dead zone reports out of range");

  printf("arm_base_cal_selftest: %d pass, %d fail\n", g_pass, g_fail);
  return (g_fail == 0) ? 0 : 1;
}
