#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
rm_arm 标定 / 复测探针（COM 口抓 0x10 状态帧）

用途：
  status  —— 看一眼当前板上状态（q/tgt/pitch/status 位、帧率、CRC 错）
  zero    —— T3「断电重启零位复现」：多轮断电上电，记每轮停稳后的四关节角，算极差
  lut     —— J1 九点 LUT 复测：逐点摆位，记 AS5600 原始角（需 ARM_BASE_DIAG_RAW=1 固件）

协议：A5 | type | len | payload | CRC8(poly 0x07, init 0x00, 前 4+len 字节)
0x10 载荷 19B：q1..q4 int16(0.1°) | tgt1..tgt4 int16(0.1°) | pitch int16(0.1°) | status uint8

跑之前把 ArmHost 关掉（同一个 COM 口不能两处同时开）。
"""

import argparse
import csv
import datetime
import os
import statistics
import struct
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("缺 pyserial：python -m pip install pyserial")

SOF = 0xA5
T_STATUS = 0x10
LEN_STATUS = 19

ST_BIT = [
    (0x01, "自动"),
    (0x02, "回零中"),
    (0x04, "故障"),      # 也被 T3 复用为「越限钳位」
    (0x08, "运动中"),
    (0x10, "I2C失效"),
    (0x20, "指令超时"),
    (0x40, "保留6"),
    (0x80, "保留7"),
]

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib_out")


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            if c & 0x80:
                c = ((c << 1) ^ 0x07) & 0xFF
            else:
                c = (c << 1) & 0xFF
    return c


def build_frame(ftype, payload=b"\x00"):
    body = bytes([SOF, ftype, len(payload)]) + bytes(payload)
    return body + bytes([crc8(body)])


def i16(buf, off):
    v = buf[off] | (buf[off + 1] << 8)
    return v - 0x10000 if v & 0x8000 else v


class FrameReader:
    """流式解帧，只留最后一条指定类型的帧。"""

    def __init__(self, port):
        self.port = port
        self.buf = bytearray()
        self.crc_err = 0
        self.frame_err = 0
        self.last = None      # (type, payload)
        self.count = 0
        self.queue = []

    def pump(self):
        try:
            chunk = self.port.read(256)
        except Exception:
            return
        if chunk:
            self.buf.extend(chunk)
        while True:
            if len(self.buf) < 4:
                return
            if self.buf[0] != SOF:
                try:
                    idx = self.buf.index(SOF, 1)
                except ValueError:
                    self.buf.clear()
                    return
                del self.buf[:idx]
                continue
            ln = self.buf[2]
            total = 4 + ln
            if len(self.buf) < total:
                return
            body = bytes(self.buf[:total - 1])
            if crc8(body) != self.buf[total - 1]:
                self.crc_err += 1
                del self.buf[:1]
                continue
            self.last = (self.buf[1], bytes(self.buf[3:3 + ln]))
            self.queue.append(self.last)
            self.count += 1
            del self.buf[:total]

    def take(self):
        out = self.queue
        self.queue = []
        return out

    def status(self):
        if self.last and self.last[0] == T_STATUS and len(self.last[1]) == LEN_STATUS:
            return parse_status(self.last[1])
        return None


def parse_status(pl):
    return {
        "q": [i16(pl, 0) / 10.0, i16(pl, 2) / 10.0, i16(pl, 4) / 10.0, i16(pl, 6) / 10.0],
        "tgt": [i16(pl, 8) / 10.0, i16(pl, 10) / 10.0, i16(pl, 12) / 10.0, i16(pl, 14) / 10.0],
        "pitch": i16(pl, 16) / 10.0,
        "status": pl[18],
    }


def decode_st(v):
    on = [name for bit, name in ST_BIT if v & bit]
    return f"0x{v:02X}" + (" [" + ",".join(on) + "]" if on else " [空闲·手动]")


def open_port(port, baud, wait_s=45.0):
    """板子重新枚举后 COM 会短暂消失，重试到出现为止。"""
    t0 = time.time()
    last_err = None
    while time.time() - t0 < wait_s:
        try:
            p = serial.Serial(port, baud, timeout=0.2)
            time.sleep(0.2)
            p.reset_input_buffer()
            return p
        except Exception as e:
            last_err = e
            time.sleep(0.3)
    raise SystemExit(f"打不开 {port}（等了 {wait_s:.0f}s）：{last_err}\n"
                     f"→ 关掉 ArmHost / 串口助手；确认板子已上电、设备管理器里有该 COM。")


def collect(port, baud, seconds, need_status=True):
    p = open_port(port, baud)
    rd = FrameReader(p)
    t_end = time.time() + seconds
    while time.time() < t_end:
        rd.pump()
    p.close()
    return rd


def find_port(baud, wait_s=20.0):
    """扫描所有 COM 口，返回第一个能吐出 A5 帧的。烧录/拔插后 COM 号会变，靠这个兜底。"""
    from serial.tools import list_ports
    t_end = time.time() + wait_s
    while time.time() < t_end:
        cands = [p.device for p in list_ports.comports()]
        for dev in cands:
            try:
                p = serial.Serial(dev, baud, timeout=0.2)
            except Exception:
                continue
            rd = FrameReader(p)
            t_burst = time.time() + 0.8
            hits = 0
            while time.time() < t_burst:
                rd.pump()
                if rd.queue:
                    hits += len(rd.take())
                if hits >= 2:
                    break
            p.close()
            if hits >= 2:
                print(f"自动识别到设备口：{dev}")
                return dev
        time.sleep(0.5)
    return None


def cmd_status(args):
    port = args.port
    if port.lower() == "auto":
        port = find_port(args.baud) or sys.exit("没扫到会发 A5 帧的串口。")
    rd = collect(port, args.baud, args.seconds)
    s = rd.status()
    if not s:
        print(f"没抓到 0x10 状态帧（收到 {rd.count} 帧，CRC 错 {rd.crc_err}）")
        return 1
    hz = rd.count / max(args.seconds, 0.001)
    print(f"帧数 {rd.count}，约 {hz:.1f} Hz，CRC 错 {rd.crc_err}")
    print(f"q    = {s['q'][0]:7.1f} {s['q'][1]:7.1f} {s['q'][2]:7.1f} {s['q'][3]:7.1f}")
    print(f"tgt  = {s['tgt'][0]:7.1f} {s['tgt'][1]:7.1f} {s['tgt'][2]:7.1f} {s['tgt'][3]:7.1f}")
    print(f"pitch= {s['pitch']:7.1f}   status = {decode_st(s['status'])}")
    if s["status"] & 0x10:
        print("⚠️  bit4 I²C 失效：先查传感器线，别急着标定。")
    return 0


def cmd_send(args):
    """发一帧。0x20 用 --q/--duration/--profile，其他用 --hex。"""
    if args.hex:
        pl = bytes.fromhex(args.hex.replace(" ", ""))
    elif args.type == 0x20:
        if len(args.q) != 4:
            sys.exit("0x20 需要 4 个角：--q q1 q2 q3 q4")
        pl = b"".join(struct.pack("<h", int(round(x * 10))) for x in args.q)
        pl += struct.pack("<H", args.duration) + bytes([args.profile])
    else:
        pl = bytes([args.byte])

    p = open_port(args.port, args.baud)
    p.write(build_frame(args.type, pl))
    p.flush()
    time.sleep(0.15)
    rd = FrameReader(p)
    t_end = time.time() + 1.2
    while time.time() < t_end:
        rd.pump()
    p.close()
    s = rd.status()
    print(f"已发 0x{args.type:02X} 载荷={pl.hex(' ')}")
    if s:
        print(f"q = {s['q'][0]:7.1f} {s['q'][1]:7.1f} {s['q'][2]:7.1f} {s['q'][3]:7.1f}"
              f"   tgt = {s['tgt'][0]:7.1f} {s['tgt'][1]:7.1f} {s['tgt'][2]:7.1f} {s['tgt'][3]:7.1f}")
        print(f"status = {decode_st(s['status'])}")
    return 0


def cmd_zero_watch(args):
    """无人值守版：一直挂着串口，自动识别「断电→上电」的上电沿并记录停稳后的 q。

    使用：先启动本命令，然后按提示给板子断电/上电，脚本自己记，超时退出。
    """
    print(f"守护 {args.total:.0f}s，监听 {args.port}。现在可以去断电/上电，"
          f"每次上电后我会等 {args.settle:.0f}s 再取 {args.dwell:.1f}s 数据。", flush=True)
    rows = []
    p = None
    rd = None
    last_frame = time.time()
    online = True          # 启动即当作在线，避免把「已经在跑」误记成一次上电
    up_edge_t = 0.0
    sampling_from = None
    buf = []
    t_start = time.time()
    deadline = t_start + args.total

    while time.time() < deadline:
        now = time.time()
        if p is None:
            if online:                           # 句柄已失效 → 掉电沿
                online = False
                sampling_from = None
                buf = []
                print(f"[{now - t_start:6.1f}s] 掉线（断电）", flush=True)
            try:
                p = serial.Serial(args.port, args.baud, timeout=0.15)
                p.reset_input_buffer()
                rd = FrameReader(p)
            except Exception:
                p = None
                time.sleep(0.3)
                continue

        got = 0
        try:
            rd.pump()
            for t, pl in rd.take():
                got += 1
                if (sampling_from is not None) and (now >= sampling_from) \
                        and t == T_STATUS and len(pl) == LEN_STATUS:
                    buf.append(parse_status(pl))
        except Exception:                       # 掉电后句柄失效
            try:
                p.close()
            except Exception:
                pass
            p = None
            if online:
                online = False
                sampling_from = None
                buf = []
                print(f"[{now - t_start:6.1f}s] 掉线（断电）", flush=True)
            continue

        if got:
            last_frame = now
        alive = (now - last_frame) < 0.8

        if alive and not online:                 # 上电沿
            online = True
            up_edge_t = now
            sampling_from = now + args.settle
            buf = []
            print(f"[{now - t_start:6.1f}s] 检测到上电，等 {args.settle:.0f}s 停稳…", flush=True)
        elif not alive and online:               # 掉电沿
            online = False
            sampling_from = None
            buf = []
            print(f"[{now - t_start:6.1f}s] 掉线（断电）", flush=True)

        if online and sampling_from and now - sampling_from >= args.dwell and buf:
            qs = list(zip(*[b["q"] for b in buf]))
            med = [statistics.median(x) for x in qs]
            st = buf[-1]["status"]
            rows.append({"round": len(rows) + 1, "t": round(up_edge_t - t_start, 1),
                         "q1": med[0], "q2": med[1], "q3": med[2], "q4": med[3],
                         "status": f"0x{st:02X}", "n": len(buf)})
            print(f"    → 第 {len(rows)} 次上电：q = "
                  f"{med[0]:7.1f} {med[1]:7.1f} {med[2]:7.1f} {med[3]:7.1f}"
                  f"  status={decode_st(st)}  ({len(buf)} 帧)", flush=True)
            sampling_from = None
            buf = []
            if len(rows) >= args.rounds:
                print(f"\n已收满 {args.rounds} 次上电，提前结束。", flush=True)
                break

        time.sleep(0.02)

    if p is not None:
        try:
            p.close()
        except Exception:
            pass

    if len(rows) < 2:
        print(f"\n只记录到 {len(rows)} 次上电，不够算极差。", flush=True)
        return 1

    print("\n=== 断电重启零位复现（判据 ≤1°） ===")
    print(f"{'轴':<5}{'极小':>9}{'极大':>9}{'极差':>9}{'判定':>8}")
    for k in ("q1", "q2", "q3", "q4"):
        vs = [r[k] for r in rows]
        span = max(vs) - min(vs)
        print(f"{k:<5}{min(vs):9.1f}{max(vs):9.1f}{span:9.1f}{'✅' if span <= 1.0 else '❌':>8}")

    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f"zero_repeat_{datetime.datetime.now():%Y%m%d_%H%M}.csv")
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"\n已存 {path}")
    return 0


def cmd_trace(args):
    """长时间采样 q1，自动把「停稳段」识别成七个台阶（用于手掰底座逐点标定）。"""
    port = args.port
    if port.lower() == "auto":
        port = find_port(args.baud) or sys.exit("没扫到会发 A5 帧的串口。")
        args.port = port
    p = open_port(port, args.baud)
    rd = FrameReader(p)
    buckets = {}
    t0 = time.time()
    print(f"采样 {args.total:.0f}s：请按顺序摆 7 个位置，每处停 ≥{args.min_hold:.0f}s。", flush=True)
    while time.time() - t0 < args.total:
        rd.pump()
        now = time.time()
        for t, pl in rd.take():
            if t == T_STATUS and len(pl) == LEN_STATUS:
                buckets.setdefault(int((now - t0) * 2), []).append(parse_status(pl)["q"][0])
        if int((now - t0)) % 30 == 0 and buckets:
            last = buckets[max(buckets)]
            print(f"  [{now - t0:5.0f}s] 当前 raw = {statistics.median(last):7.2f}", flush=True)
            time.sleep(1.0)
    p.close()

    series = [(k / 2.0, statistics.median(v)) for k, v in sorted(buckets.items()) if v]
    if not series:
        print("没抓到数据。")
        return 1

    plats = []
    i = 0
    while i < len(series):
        j = i
        while j + 1 < len(series) and abs(series[j + 1][1] - series[i][1]) < args.tol_seg:
            j += 1
        if (j - i + 1) >= args.min_hold * 2:
            vals = [v for _, v in series[i:j + 1]]
            plats.append((series[i][0], series[j][0], statistics.median(vals),
                          max(vals) - min(vals)))
        i = j + 1

    print(f"\n=== 识别到 {len(plats)} 个停稳台阶（容差 {args.tol_seg}°，≥{args.min_hold:.0f}s） ===")
    print(f"{'#':>3}{'起始s':>8}{'结束s':>8}{'保持s':>8}{'raw中位':>10}{'散布':>7}")
    for n, (a, b, med, sp) in enumerate(plats, 1):
        print(f"{n:>3}{a:8.1f}{b:8.1f}{b - a:8.1f}{med:10.3f}{sp:7.2f}")

    os.makedirs(OUT_DIR, exist_ok=True)
    stamp = f"{datetime.datetime.now():%Y%m%d_%H%M}"
    with open(os.path.join(OUT_DIR, f"trace_{stamp}.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "raw_deg"])
        w.writerows(series)
    print(f"\n原始时间序列已存 {os.path.join(OUT_DIR, f'trace_{stamp}.csv')}")
    return 0


def cmd_sweep(args):
    """连续采样 q1，只看它到底动没动（判断编码器/磁铁是否有效）。"""
    port = args.port
    if port.lower() == "auto":
        port = find_port(args.baud) or sys.exit("没扫到会发 A5 帧的串口。")
    p = open_port(port, args.baud)
    rd = FrameReader(p)
    vals = []
    t0 = time.time()
    print(f"连续采样 {args.total:.0f}s，现在开始转…", flush=True)
    while time.time() - t0 < args.total:
        rd.pump()
        for t, pl in rd.take():
            if t == T_STATUS and len(pl) == LEN_STATUS:
                vals.append(parse_status(pl)["q"][0])
        time.sleep(0.005)
    p.close()

    if not vals:
        print("无数据")
        return 1
    print(f"共 {len(vals)} 帧   min={min(vals):.2f}   max={max(vals):.2f}   "
          f"跨度={max(vals) - min(vals):.2f}°   首={vals[0]:.2f}   末={vals[-1]:.2f}")
    step = max(1, len(vals) // 24)
    print("抽样序列：" + " ".join(f"{v:.1f}" for v in vals[::step]))
    if max(vals) - min(vals) < 1.0:
        print("\n⚠️ 跨度 <1°：轴转了但读数不动 → 磁铁脱开/气隙过大/芯片卡死。")
    else:
        print("\n✅ 读数跟随转动，编码器有效。")
    return 0


def cmd_zero(args):
    if args.watch:
        return cmd_zero_watch(args)
    """断电重启零位复现：每轮断电→上电→等回零停稳→取 q，最后算极差。"""
    rows = []
    print(__doc__)
    for i in range(1, args.rounds + 1):
        print(f"\n=== 第 {i}/{args.rounds} 轮 ===")
        if i > 0:
            input("① 先托住手臂（断电会失去保持力矩），给板子断电，按回车…")
        input("② 给板子上电，等 USB 枚举出来，按回车（我会等 COM 出现）…")
        t0 = time.time()
        rd = collect(args.port, args.baud, args.settle)
        reopened = time.time() - t0
        s = rd.status()
        if not s:
            print(f"  这轮没抓到状态帧（{rd.count} 帧）；跳过。")
            continue
        rows.append({"round": i, "q1": s["q"][0], "q2": s["q"][1],
                     "q3": s["q"][2], "q4": s["q"][3],
                     "pitch": s["pitch"], "status": f"0x{s['status']:02X}",
                     "reopen_s": round(reopened - args.settle, 2)})
        print(f"  q = {s['q'][0]:7.1f} {s['q'][1]:7.1f} {s['q'][2]:7.1f} {s['q'][3]:7.1f}"
              f"   status={decode_st(s['status'])}")

    if len(rows) < 2:
        print("\n轮次不够，没法定量。")
        return 1

    print("\n=== 结果（判据：偏差 ≤1°） ===")
    print(f"{'轴':<5}{'极小':>9}{'极大':>9}{'极差':>9}{'判定':>8}")
    for k in ("q1", "q2", "q3", "q4"):
        vs = [r[k] for r in rows]
        span = max(vs) - min(vs)
        print(f"{k:<5}{min(vs):9.1f}{max(vs):9.1f}{span:9.1f}"
              f"{'✅' if span <= 1.0 else '❌':>8}")
    print("\n提示：J1 由 AS5600 绝对编码器 + 闭环保证；J2–J4 是开环位置舵机，")
    print("      极差主要来自舵机自身的重复性与机械间隙，不是软件能消掉的。")

    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f"zero_repeat_{datetime.datetime.now():%Y%m%d_%H%M}.csv")
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"\n已存 {path}")
    return 0


LUT_TABLE = [(15.120922, 145.0), (45.121672, 90.0), (153.874391, 0.0),
             (211.625834, -45.0), (238.626509, -90.0),
             (285.127672, -145.0), (311.378328, -180.0)]


def cmd_lut(args):
    """九点复测：逐点摆位 → 抓 q1（diag 固件下即 AS5600 原始角）。"""
    print("前提：固件已改 ARM_BASE_DIAG_RAW=1 并烧录；J1 舵机已断电（手掰底座）。")
    print("基准：桌面贴量角器，或弦长法（见 docs/AS5600_零点标定_实操.md）。\n")
    rows = []
    for mech in (145.0, 90.0, 0.0, -45.0, -90.0, -145.0, -180.0):
        print(f"--- 目标机械角 {mech:+.0f}° ---")
        input("   摆好按回车（读数期间别碰底座）…")
        vals = []
        p = open_port(args.port, args.baud)
        rd = FrameReader(p)
        t_end = time.time() + args.dwell
        while time.time() < t_end:
            rd.pump()
            s = rd.status()
            if s:
                vals.append(s["q"][0])
        p.close()
        if not vals:
            print("   没抓到，跳过。")
            continue
        med = statistics.median(vals)
        sp = max(vals) - min(vals)
        old = min(LUT_TABLE, key=lambda t: abs(t[1] - mech))
        dev = med - old[0]
        rows.append({"mech": mech, "raw_meas": med, "raw_table": old[0],
                     "dev": dev, "jitter": sp, "n": len(vals)})
        print(f"   实测 raw = {med:8.3f}°  (散布 {sp:.2f}°, {len(vals)} 帧)"
              f"   表值 {old[0]:8.3f}°   偏差 {dev:+6.2f}°")

    if not rows:
        return 1

    print("\n=== 汇总 ===")
    print(f"{'目标mech':>9}{'实测raw':>10}{'表raw':>10}{'偏差':>8}{'散布':>7}")
    for r in rows:
        flag = "  ⚠️" if abs(r["dev"]) > args.tol else ""
        print(f"{r['mech']:9.1f}{r['raw_meas']:10.3f}{r['raw_table']:10.3f}"
              f"{r['dev']:+8.2f}{r['jitter']:7.2f}{flag}")

    bad = [r for r in rows if abs(r["dev"]) > args.tol]
    print(f"\n偏差超 {args.tol}° 的节点：{len(bad)} 个"
          + ("（需要重写 LUT）" if bad else "（LUT 仍然有效）"))

    print("\n---- 可直接替换的 C 表（按实测 raw + 原 mech） ----")
    print("static const arm_base_cal_point_t s_lut[] =")
    print("{")
    for r in sorted(rows, key=lambda x: x["raw_meas"]):
        print(f"  {{ {r['raw_meas']:9.6f}f, {r['mech']:7.1f}f }},")
    print("};")

    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f"lut_{datetime.datetime.now():%Y%m%d_%H%M}.csv")
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"\n已存 {path}")
    return 0


def main():
    ap = argparse.ArgumentParser(description="rm_arm 标定探针")
    ap.add_argument("cmd", choices=["status", "zero", "lut", "send", "trace", "sweep"])
    ap.add_argument("--port", default="COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--total", type=float, default=300.0, help="watch/trace 总时长(s)")
    ap.add_argument("--min-hold", type=float, default=3.0, help="trace：台阶最短保持(s)")
    ap.add_argument("--tol-seg", type=float, default=0.4, help="trace：台阶内允许波动(°)")
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--settle", type=float, default=5.0, help="上电后等多久再取数")
    ap.add_argument("--dwell", type=float, default=2.0, help="每个点采样多久")
    ap.add_argument("--tol", type=float, default=3.0, help="LUT 偏差报警阈值(°)")
    ap.add_argument("--watch", action="store_true", help="zero：无人值守，自动识别上电沿")
    ap.add_argument("--type", type=lambda x: int(x, 0), default=0x20)
    ap.add_argument("--q", type=float, nargs=4, default=[0, 90, 90, 60])
    ap.add_argument("--duration", type=int, default=1000)
    ap.add_argument("--profile", type=int, default=1)
    ap.add_argument("--byte", type=int, default=1)
    ap.add_argument("--hex", default="")
    args = ap.parse_args()
    if args.port.lower() == "auto":
        args.port = find_port(args.baud) or sys.exit("没扫到会发 A5 帧的串口。")
    return {"status": cmd_status, "zero": cmd_zero, "lut": cmd_lut,
            "send": cmd_send, "trace": cmd_trace, "sweep": cmd_sweep}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
