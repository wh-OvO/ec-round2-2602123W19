#include <math.h>
#include <stdio.h>

#include "arm_base_cal.h"

typedef struct
{
  float raw;
  float mech;
} test_point_t;

static const test_point_t points[] =
{
  {  15.120922f,  145.0f },
  {  45.121672f,   90.0f },
  { 153.874391f,    0.0f },
  { 211.625834f,  -45.0f },
  { 238.626509f,  -90.0f },
  { 285.127672f, -145.0f },
  { 311.378328f, -180.0f }
};

static int g_pass;
static int g_fail;

static void check_close(float actual, float expected, const char *name)
{
  if (fabsf(actual - expected) <= 0.001f)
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

  for (i = 0u; i < n; i++)
  {
    check_close(arm_base_raw_to_deg(points[i].raw), points[i].mech,
                "LUT node");
  }

  for (i = 1u; i < n; i++)
  {
    const float mid_raw = 0.5f * (points[i - 1u].raw + points[i].raw);
    const float mid_mech = 0.5f * (points[i - 1u].mech + points[i].mech);
    check_close(arm_base_raw_to_deg(mid_raw), mid_mech,
                "linear midpoint");
  }

  prev = arm_base_raw_to_deg(points[0].raw);
  for (float raw = points[0].raw; raw <= points[n - 1u].raw; raw += 0.25f)
  {
    const float now = arm_base_raw_to_deg(raw);
    if (now > prev + 0.0001f)
    {
      monotonic = 0;
      break;
    }
    prev = now;
  }
  check(monotonic, "monotonic inside calibrated range");

  check_close(arm_base_raw_to_deg(0.0f),
              145.0f + (0.0f - points[0].raw) *
                      (points[1].mech - points[0].mech) /
                      (points[1].raw - points[0].raw),
              "positive-end extrapolation");

  check_close(arm_base_raw_to_deg(320.0f),
              points[n - 2u].mech + (320.0f - points[n - 2u].raw) *
                      (points[n - 1u].mech - points[n - 2u].mech) /
                      (points[n - 1u].raw - points[n - 2u].raw),
              "negative-end extrapolation");

  check_close(arm_base_raw_to_deg(-1.0f), arm_base_raw_to_deg(359.0f),
              "negative raw wraps to 359");
  check_close(arm_base_raw_to_deg(361.0f), arm_base_raw_to_deg(1.0f),
              "raw above 360 wraps to 1");
  check_close(arm_base_raw_to_deg(360.0f), arm_base_raw_to_deg(0.0f),
              "360 wraps to 0");

  check(arm_base_raw_to_deg(350.0f) > 145.0f,
        "wrap gap chooses nearest positive endpoint");
  check(arm_base_raw_to_deg(320.0f) < -180.0f,
        "wrap gap chooses nearest negative endpoint");

  printf("arm_base_cal_selftest: %d pass, %d fail\n", g_pass, g_fail);
  return (g_fail == 0) ? 0 : 1;
}
