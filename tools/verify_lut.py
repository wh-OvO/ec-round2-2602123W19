# -*- coding: utf-8 -*-
"""离线验证 arm_base_cal.c 的新 LUT + OFFSET 映射（与 C 实现逐行对应）。"""
LUT = [(0.0, 155.0), (27.5, 135.0), (66.8, 90.0), (120.2, 45.0), (166.4, 0.0),
       (213.1, -45.0), (254.9, -90.0), (306.0, -135.0), (325.3, -148.0)]
OFF = 17.2


def n360(a):
    while a < 0:
        a += 360
    while a >= 360:
        a -= 360
    return a


def conv(raw_in):
    r = n360(raw_in + OFF)

    def lv(a, b, x):
        return a[1] + (x - a[0]) / (b[0] - a[0]) * (b[1] - a[1])

    if r < LUT[0][0]:
        return lv(LUT[0], LUT[1], r)
    if r > LUT[-1][0]:
        if ((LUT[0][0] + 360) - r) < (r - LUT[-1][0]):
            return lv(LUT[0], LUT[1], r - 360)
        return lv(LUT[-2], LUT[-1], r)
    for i in range(1, len(LUT)):
        if r <= LUT[i][0]:
            return lv(LUT[i - 1], LUT[i], r)
    return LUT[-1][1]


cases = [(149.2, 0.0), (-210.8, 0.0), (103.0, 45.0), (49.6, 90.0), (10.3, 135.0),
         (342.8, 155.0), (-17.2, 155.0), (195.9, -45.0), (237.7, -90.0),
         (288.8, -135.0), (308.1, -148.0), (0.0, None), (350.0, None), (330.0, None)]

print("raw输入     期望      算出      误差")
bad = 0
for raw, exp in cases:
    got = conv(raw)
    if exp is None:
        print(f"{raw:9.1f}{'-':>10}{got:10.2f}{'-':>9}")
    else:
        e = got - exp
        bad += abs(e) > 0.05
        print(f"{raw:9.1f}{exp:10.1f}{got:10.2f}{e:9.2f}")

seq = [conv(-17.2 + 5 * i) for i in range(66)]
mono = all(seq[i] >= seq[i + 1] for i in range(len(seq) - 1))
print("\n单调性（raw 每 +5° 走一遍）：", "递减 OK" if mono else "❌ 非单调")
print(f"接缝连续性：raw 359.9 -> {conv(359.9):.2f}°，raw 0.1 -> {conv(0.1):.2f}°，"
      f"差 {abs(conv(359.9) - conv(0.1)):.2f}°")
print("超差点数：", bad)
