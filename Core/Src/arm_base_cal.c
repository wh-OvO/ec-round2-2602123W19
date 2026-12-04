#include "arm_base_cal.h"

#include <stddef.h>
#include <stdint.h>

typedef struct
{
  float raw_deg;
  float mech_deg;
} arm_base_cal_point_t;

/* 2026-12-04 实测标定（J1 底座）。★ 第一次真实测量，旧表作废。
 *
 * 旧表（2026-11-29）的 7 个 raw 值是"由旧线性标定反推"出来的假值，
 * 本次实测与旧值最大相差 14°，已整体废弃。
 *
 * 角度基准：用户目测 45° 网格（手机 + 照片比对）。0° 位复测两次
 * 相差 0.8°（149.2 / 148.4），说明基准可复现；单点绝对精度约 ±7°。
 *
 * 两端是机械硬限位（顶死读到的值），mech 由实测斜率反推：
 *   正向限位 raw 342.8 → +155.0°，负向限位 raw 308.1 → −148.0°。
 *   ★ 实际行程只有约 303°，所以名义上的 −180° 根本到不了；软限位已在
 *     arm_cfg.c 收到 [−145, +145]（两端各留 3°/10° 余量），下发 −180
 *     这种越界目标会先被钳位，不会再一路撞死硬限位。
 *
 * ★ 为什么要有 OFFSET：行程两端 raw 是 308.1 和 342.8，跨过 0/360
 *   接缝，直接按升序查表会在接缝处算出错误角度。把 raw 整体平移
 *   17.2°，让正向限位正好落到 0°，全行程就变成 [0, 325.3] 的连续
 *   区间，插值不再需要跨接缝。 */
#define ARM_BASE_RAW_OFFSET   17.2f

static const arm_base_cal_point_t s_lut[] =
{
  {   0.0f,  155.0f },   /* 正向机械硬限位（raw 342.8，mech 斜率推算） */
  {  27.5f,  135.0f },
  {  66.8f,   90.0f },
  { 120.2f,   45.0f },
  { 166.4f,    0.0f },   /* 标定原点（raw 149.2） */
  { 213.1f,  -45.0f },
  { 254.9f,  -90.0f },
  { 306.0f, -135.0f },   /* 该点基准只有两条线，精度略差 */
  { 325.3f, -148.0f }    /* 负向机械硬限位（raw 308.1，mech 斜率推算） */
};

#define ARM_BASE_CAL_N ((uint32_t)(sizeof(s_lut) / sizeof(s_lut[0])))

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

static float line_value(const arm_base_cal_point_t *a,
                        const arm_base_cal_point_t *b,
                        float raw_deg)
{
  const float t = (raw_deg - a->raw_deg) / (b->raw_deg - a->raw_deg);
  return a->mech_deg + t * (b->mech_deg - a->mech_deg);
}

float arm_base_raw_to_deg(float raw_deg)
{
  const float raw = norm360(raw_deg + ARM_BASE_RAW_OFFSET);
  uint32_t i;

  /* 0° 以下属于正向限位之外，沿第一段外推，保留过冲方向。 */
  if (raw < s_lut[0].raw_deg)
  {
    return line_value(&s_lut[0], &s_lut[1], raw);
  }

  if (raw > s_lut[ARM_BASE_CAL_N - 1u].raw_deg)
  {
    /* 0/360° 接缝外无法唯一判断 continued rotation 的方向；
     * 取圆周距离最近的端点外推。正常行程不会进入这段空白。 */
    if (((s_lut[0].raw_deg + 360.0f) - raw) <
        (raw - s_lut[ARM_BASE_CAL_N - 1u].raw_deg))
    {
      return line_value(&s_lut[0], &s_lut[1], raw - 360.0f);
    }
    return line_value(&s_lut[ARM_BASE_CAL_N - 2u],
                      &s_lut[ARM_BASE_CAL_N - 1u], raw);
  }

  for (i = 1u; i < ARM_BASE_CAL_N; i++)
  {
    if (raw <= s_lut[i].raw_deg)
    {
      return line_value(&s_lut[i - 1u], &s_lut[i], raw);
    }
  }

  return s_lut[ARM_BASE_CAL_N - 1u].mech_deg;
}
