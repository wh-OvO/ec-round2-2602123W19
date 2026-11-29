#include "arm_base_cal.h"

#include <stddef.h>
#include <stdint.h>

typedef struct
{
  float raw_deg;
  float mech_deg;
} arm_base_cal_point_t;

/* 2026-11-29 用户修正后的 7 点，按原始角升序排列。
 * raw 由旧线性标定反推；mech 是用户摆出的机械角。临时表，待独立基准复测。 */
static const arm_base_cal_point_t s_lut[] =
{
  {  15.120922f,  145.0f },
  {  45.121672f,   90.0f },
  { 153.874391f,    0.0f },
  { 211.625834f,  -45.0f },
  { 238.626509f,  -90.0f },
  { 285.127672f, -145.0f },
  { 311.378328f, -180.0f }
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
  const float raw = norm360(raw_deg);
  uint32_t i;

  /* 15.12° 以下属于 +145° 端外，沿第一段外推，保留过冲方向。 */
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
