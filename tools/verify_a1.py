#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A1 笛卡尔逆解（0x34）边界实测 —— 不需要舵机供电，只看返回码。

判据来源：任务书 A1「可达性判定正确；奇异位形与越限有处理」。
固件几何：L1 = 43 mm（肩高）、L2 = 105 mm（臂长）→ 可达斜距 [62, 148] mm。
J1 软限位 ±145°、J2 30~180°、J3 0~180°、J4 0~120°。

用法：python tools/verify_a1.py --port COM5
"""
import argparse
import struct
import sys
import time

import arm_probe as ap

T_CART = 0x34
LEN_CART_REPLY = 1

CODE = {
    0x00: "OK 执行",
    0x01: "NOT_READY 几何未标定",
    0x02: "UNREACHABLE 超可达范围",
    0x03: "SING_BASE 底座奇异(已执行)",
    0x04: "SING_AXIS 肩轴心(拒绝)",
    0x05: "LIMITED 越软限位(拒绝)",
    0x06: "FAULT 故障态",
    0x07: "BADLEN 长度错",
}


def cart_payload(x_mm, y_mm, z_mm, dur=500, profile=1):
    """x,y,z int16 @0.1mm + duration u16 + profile u8 = 9 B，小端。"""
    return struct.pack(
        "<hhhHB",
        int(round(x_mm * 10.0)),
        int(round(y_mm * 10.0)),
        int(round(z_mm * 10.0)),
        dur,
        profile,
    )


def ask_cart(p, rd, payload, timeout=2.0):
    p.write(ap.build_frame(T_CART, payload))
    t0 = time.time()
    while (time.time() - t0) < timeout:
        rd.pump()
        for t, pl in rd.take():
            if t == T_CART and len(pl) == LEN_CART_REPLY:
                return pl[0]
        time.sleep(0.002)
    return None


def snapshot(p, rd, seconds=0.6):
    last = None
    t0 = time.time()
    while (time.time() - t0) < seconds:
        rd.pump()
        for t, pl in rd.take():
            if t == ap.T_STATUS and len(pl) == ap.LEN_STATUS:
                last = ap.parse_status(pl)
        time.sleep(0.002)
    return last


# (说明, x, y, z, 期望码)
CASES = [
    ("正常可达  d≈80mm θ=0°", 80.0, 0.0, 43.0, 0x00),
    ("θ=180°→−180° 超软限位", -100.0, 0.0, 43.0, 0x05),
    ("超可达  d=300mm", 300.0, 0.0, 43.0, 0x02),
    ("底座轴心 r=0 竖直上方", 0.0, 0.0, 120.0, 0x03),
    ("肩轴心  d≈0 (0,0,0)", 0.0, 0.0, 0.0, 0x04),
]


def main():
    apg = argparse.ArgumentParser()
    apg.add_argument("--port", default="COM5")
    args = apg.parse_args()

    p = ap.open_port(args.port, 115200)
    rd = ap.FrameReader(p)
    try:
        s0 = snapshot(p, rd, 0.8)
        print("=" * 74)
        print("A1 笛卡尔逆解边界实测")
        print("=" * 74)
        if s0:
            print("起始 status = 0x%02X %s" % (s0["status"], ap.decode_st(s0["status"])))
            print("起始 q      = %s" % s0["q"])
        print()

        rows = []
        for name, x, y, z, exp in CASES:
            code = ask_cart(p, rd, cart_payload(x, y, z))
            got_s = CODE.get(code, "无应答" if code is None else "未知0x%02X" % code)
            ok = (code == exp)
            rows.append((name, exp, code, ok))
            print("  %-26s 期望 %-24s → %s" % (
                name, CODE.get(exp, "?"), ("✅ " if ok else "❌ ") + got_s))
            time.sleep(0.25)

        # 长度错：故意发 5 字节
        code = ask_cart(p, rd, b"\x01\x02\x03\x04\x05")
        ok = (code == 0x07)
        rows.append(("载荷长度错(5B)", 0x07, code, ok))
        print("  %-26s 期望 %-24s → %s" % (
            "载荷长度错(5B)", CODE[0x07],
            ("✅ " if ok else "❌ ") + CODE.get(code, "无应答" if code is None else "?")))

        print()
        n_ok = sum(1 for r in rows if r[3])
        print("=" * 74)
        print("结果：%d / %d 通过    CRC 错 = %d" % (n_ok, len(rows), rd.crc_err))
        s1 = snapshot(p, rd, 0.6)
        if s1:
            print("结束 status = 0x%02X %s" % (s1["status"], ap.decode_st(s1["status"])))
        print("=" * 74)
        return 0 if n_ok == len(rows) else 1
    finally:
        try:
            p.close()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
