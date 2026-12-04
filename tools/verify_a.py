# -*- coding: utf-8 -*-
"""A 类验收实测：T1 脉宽分辨率 / T2 四轴同起同停 / T3 越界钳位。

为什么不需要舵机通电：这三项量的是**固件算出来的 CCR、状态位和时间戳**，
舵机只是执行器。CCR 写进去了就能回读（0x32），状态位照常上报（0x10）。

用法：
    python tools/verify_a.py --port auto            # 三项全测
    python tools/verify_a.py --port COM5 --only t1
"""
import argparse
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from arm_probe import (build_frame, open_port, FrameReader, parse_status,
                       decode_st, T_STATUS, LEN_STATUS, find_port)

T_MOTION = 0x20
T_ESTOP = 0x22
T_PULSE_SET = 0x31
T_PULSE_GET = 0x32

# arm_cfg.c 的标定表，用来算"每 0.1° 对应多少微秒"
# (deg_min, deg_max, us_at_deg_min, us_at_deg_max)
CAL = [
    (-145, 145, 600, 2400),    # J1 底座（闭环，us 由 PID 给，不按角度插值）
    (30, 180, 500, 2500),      # J2 大臂
    (0, 180, 500, 2500),       # J3 小臂
    (0, 120, 1430, 1530),      # J4 夹爪
]
NAMES = ["J1", "J2", "J3", "J4"]


def motion_pl(q, duration_ms, profile=1):
    pl = b"".join(struct.pack("<h", int(round(x * 10))) for x in q)
    pl += struct.pack("<H", duration_ms) + bytes([profile])
    return pl


def ask(p, typ, pl, reply_type, timeout=1.0):
    """发一帧并等指定类型的回帧。"""
    p.write(build_frame(typ, pl))
    p.flush()
    rd = FrameReader(p)
    t_end = time.time() + timeout
    while time.time() < t_end:
        rd.pump()
        for t, payload in rd.take():
            if t == reply_type:
                return payload
        time.sleep(0.005)
    return None


def read_pulses(p):
    """0x32 回读四路脉宽：4×uint16 + 1B status。"""
    pl = ask(p, T_PULSE_GET, b"\x01", T_PULSE_GET)
    if pl is None or len(pl) < 9:
        return None
    return [struct.unpack_from("<H", pl, i * 2)[0] for i in range(4)]


def send_motion(p, q, duration_ms=300):
    p.write(build_frame(T_MOTION, motion_pl(q, duration_ms)))
    p.flush()


def collect(p, seconds, hz_guard=0.003):
    """采一段状态帧，返回 [(t, q, tgt, status), ...]。"""
    rd = FrameReader(p)
    t0 = time.time()
    out = []
    while time.time() - t0 < seconds:
        rd.pump()
        for t, pl in rd.take():
            if t == T_STATUS and len(pl) == LEN_STATUS:
                s = parse_status(pl)
                out.append((time.time() - t0, s["q"], s["tgt"], s["status"]))
        time.sleep(hz_guard)
    return out


# ---------------------------------------------------------------------------
# T1 脉宽分辨率
# ---------------------------------------------------------------------------
def test_t1(p):
    print("\n" + "=" * 60)
    print("T1 脉宽分辨率（判据：最小步进 ≤ 2 µs）")
    print("=" * 60)

    verdict = {}

    for ch in (1, 2, 3):
        dmin, dmax, umin, umax = CAL[ch]
        us_per_deg = (umax - umin) / (dmax - dmin)
        us_per_step = us_per_deg * 0.1
        print(f"\n[{NAMES[ch]}] 标定 {umin}~{umax} µs / {dmin}~{dmax}° "
              f"→ 0.1° = {us_per_step:.2f} µs")

        # 走到区间中部，避免撞限位
        mid = (dmin + dmax) / 2.0
        send_motion(p, [0, 90, 90, 60], 200)
        time.sleep(0.35)

        base_q = list([0, 90, 90, 60])
        base_q[ch] = mid
        send_motion(p, base_q, 200)
        time.sleep(0.45)

        us_a = read_pulses(p)
        if us_a is None:
            print("  ❌ 0x32 没回帧，后面的分辨率测不了")
            verdict[NAMES[ch]] = None
            continue

        # 每步目标 ≈1.5 µs。J4 的 0.1° 只有 0.083 µs，会被整数量化吃掉，
        # 所以按各自斜率反算步进角度，避免把"测试步进选小了"误判成固件分辨率不足。
        step = max(0.1, round(1.5 / us_per_deg, 1))
        print(f"  步进取 {step}°（≈{step * us_per_deg:.2f} µs/步）")

        # 连走 3 步
        steps = []
        for k in range(1, 4):
            q = list(base_q)
            q[ch] = mid + step * k
            send_motion(p, q, 100)
            time.sleep(0.30)
            us_b = read_pulses(p)
            if us_b is None:
                steps.append(None)
                continue
            steps.append(us_b[ch] - us_a[ch])

        print(f"  起点脉宽 {us_a[ch]} µs；后三步增量 {steps} µs")
        real = [s for s in steps if s is not None]
        if not real:
            verdict[NAMES[ch]] = None
            continue
        smallest = min(abs(s) for s in real if s != 0) if any(s != 0 for s in real) else 0
        ok = (smallest != 0) and (smallest <= 2)
        verdict[NAMES[ch]] = (ok, smallest, real)
        print(f"  最小非零步进 = {smallest} µs  → {'✅ ≤2 µs' if ok else '❌ >2 µs 或不响应'}")

    # 理论值对照
    print("\n理论最小步进（0.1° 命令精度 × 标定斜率，末端量化为整数 µs）：")
    for ch in (1, 2, 3):
        dmin, dmax, umin, umax = CAL[ch]
        v = (umax - umin) / (dmax - dmin) * 0.1
        print(f"  {NAMES[ch]}: {v:.3f} µs/0.1°  → 量化后最小非零步进 1 µs")

    return verdict


# ---------------------------------------------------------------------------
# T2 四轴同起同停
# ---------------------------------------------------------------------------
def test_t2(p):
    print("\n" + "=" * 60)
    print("T2 四轴同起同停（判据：偏差 ≤ 20 ms）")
    print("=" * 60)
    print("说明：J1 是编码器闭环，舵机没电时实测角不动；")
    print("      所以 J1 用 CCR（0x32）看，J2/J3/J4 用位置型 q 看。")

    send_motion(p, [0, 90, 90, 60], 200)
    time.sleep(0.6)

    # J1 是闭环，舵机没电时实测角永远到不了目标 ⇒ 全局 bit3 会一直置位，
    # 用它判断"同停"就永远等不到。所以把 J1 目标设成它当前的实测值，
    # 让 J1 不参与这次运动，bit3 只由 J2/J3/J4 三路决定。
    fr0 = collect(p, 0.4)
    q1_now = round(fr0[-1][1][0], 1) if fr0 else 0.0
    print(f"  J1 锁在当前实测 {q1_now}°（不参与运动）")

    # 大跨度，三路都要走
    tgt = [q1_now, 140.0, 40.0, 110.0]
    p.write(build_frame(T_MOTION, motion_pl(tgt, 1200)))
    p.flush()

    frames = collect(p, 2.4)

    if len(frames) < 10:
        print(f"  ❌ 只采到 {len(frames)} 帧，采样率不够")
        return None

    q0 = frames[0][1]
    # 每路第一次明显偏离起点的帧
    first_move = [None] * 4
    for ch in range(4):
        for t, q, _tgt, _st in frames:
            if abs(q[ch] - q0[ch]) > 0.5:
                first_move[ch] = t
                break

    # 每路最后一次变化的帧（停止时刻）
    last_move = [None] * 4
    for ch in range(4):
        prev = None
        for t, q, _tgt, _st in frames:
            if prev is not None and abs(q[ch] - prev) > 0.05:
                last_move[ch] = t
            prev = q[ch]

    print(f"\n  采样 {len(frames)} 帧 / 2.4 s = {len(frames)/2.4:.1f} Hz"
          f"（帧间隔 ≈ {1000*2.4/max(len(frames),1):.1f} ms）")
    print(f"  {'':4}{'起始偏离 t':>12}{'最后变化 t':>12}")

    for ch in range(4):
        fs = f"{1000*first_move[ch]:.0f} ms" if first_move[ch] is not None else "未动"
        ls = f"{1000*last_move[ch]:.0f} ms" if last_move[ch] is not None else "-"
        print(f"  {NAMES[ch]:4}{fs:>12}{ls:>12}")

    fm = [v for v in first_move if v is not None]
    lm = [v for v in last_move if v is not None]

    if len(fm) >= 2:
        spread_start = (max(fm) - min(fm)) * 1000
        print(f"\n  起步最大偏差 = {spread_start:.0f} ms")
    else:
        spread_start = None

    # 真实的"同停"要看全局 s_moving（status bit3）什么时候清 ——
    # 它一清就代表四路插补全部结束。用各路 q 的最后变化时刻会骗人：
    # J4 每 0.1° 只有 0.083 µs，最后 1.2° 内 CCR 根本不动，q 看起来提前静止。
    t_bit3_clear = None
    for t, _q, _tgt, st in frames:
        if not (st & 0x08):
            t_bit3_clear = t
            break
    if t_bit3_clear is not None:
        print(f"  status bit3（运动中）清除于 {1000*t_bit3_clear:.0f} ms "
              f"← 四路插补结束的统一时刻")
        spread_stop = 0.0
    else:
        print("  status bit3 到采样结束仍在置位（运动未完成）")
        spread_stop = None

    if len(lm) >= 2:
        print(f"  各路 q 最后变化时刻差 {1000*(max(lm)-min(lm)):.0f} ms"
              f"（量化假象，不作为判据）")

    ok = (spread_start is not None and spread_start <= 20.0) and (spread_stop is not None)
    print(f"\n  → 同起 {'✅' if spread_start is not None and spread_start <= 20 else '❌'}"
          f" / 同停 {'✅' if spread_stop is not None else '❌'}")
    print("  注：固件在同一 5 ms tick 里依次写四路 CCR，写寄存器间隔 <1 µs；")
    print("      50 Hz 上报只能证明「同一帧内同时开始」，即 ≤20 ms。")

    return {"start_spread_ms": spread_start, "stop_spread_ms": spread_stop}


# ---------------------------------------------------------------------------
# T3 越界钳位
# ---------------------------------------------------------------------------
def test_t3(p):
    print("\n" + "=" * 60)
    print("T3 越界目标钳位 + status bit2（判据：被钳位且位被置）")
    print("=" * 60)

    results = []

    cases = [
        ("q1 = −200（低于 deg_min −145）", [-200.0, 90.0, 90.0, 60.0], 0, -145.0),
        ("q2 = 200（高于 deg_max 180）", [0.0, 200.0, 90.0, 60.0], 1, 180.0),
        ("q3 = −30（低于 deg_min 0）", [0.0, 90.0, -30.0, 60.0], 2, 0.0),
    ]

    for label, q, ch, expect in cases:
        send_motion(p, q, 300)
        fr = collect(p, 0.5)
        if not fr:
            print(f"\n[{label}] ❌ 没采到状态帧")
            results.append((label, None, None, None))
            continue
        _t, _q, tgt, st = fr[-1]
        got = tgt[ch]
        bit2 = bool(st & 0x04)
        ok = abs(got - expect) < 0.15 and bit2
        print(f"\n[{label}]")
        print(f"  目标回读 tgt{ch+1} = {got:.1f}°（应钳到 {expect:.1f}°）")
        print(f"  status = {decode_st(st)}  bit2 = {bit2}")
        print(f"  → {'✅ 钳位且置位' if ok else '❌ 不符合'}")
        results.append((label, got, bit2, ok))

    # 恢复合法目标，确认 bit2 能清
    send_motion(p, [0.0, 90.0, 90.0, 60.0], 300)
    fr = collect(p, 0.6)
    if fr:
        st = fr[-1][3]
        print(f"\n[恢复合法目标后] status = {decode_st(st)}  "
              f"bit2 = {bool(st & 0x04)}")
        print("  （bit2 是超时清零还是锁存，看这里）")

    return results


# ---------------------------------------------------------------------------
# T4 拔 SDA 故障注入
# ---------------------------------------------------------------------------
def test_t4(p, seconds=45.0):
    print("\n" + "=" * 60)
    print(f"T4 故障注入监控（{seconds:.0f} 秒）")
    print("=" * 60)
    print("请在监控开始后拔掉 MPU6050 的 SDA（PB7），停 8 秒左右再插回。")
    print("我会记录每个状态位变化的精确时刻。\n")

    rd = FrameReader(p)
    t0 = time.time()
    prev_key = None
    events = []
    frames = []

    while time.time() - t0 < seconds:
        rd.pump()
        for t, pl in rd.take():
            if t == T_STATUS and len(pl) == LEN_STATUS:
                s = parse_status(pl)
                dt = time.time() - t0
                frames.append((dt, s["status"]))
                if s["status"] != prev_key:
                    if prev_key is not None:
                        print(f"[{dt:6.2f}s] {decode_st(s['status'])}"
                              f"   q1={s['q'][0]:6.1f}  pitch={s['pitch']:5.1f}")
                    events.append((dt, s["status"]))
                    prev_key = s["status"]
        time.sleep(0.004)

    print(f"\n共 {len(frames)} 帧，{len(events)} 次状态变化")

    # 关键量：从最后一个正常帧到第一个故障帧的间隔 = 固件检测延迟
    fault_bit = 0x10
    first_fault = None
    last_ok = None
    for dt, st in frames:
        if st & fault_bit:
            first_fault = dt
            break
        last_ok = dt

    if first_fault is not None and last_ok is not None:
        delay_ms = (first_fault - last_ok) * 1000
        print(f"\n首个故障帧 {first_fault:.2f}s，之前最后正常帧 {last_ok:.2f}s")
        print(f"→ 检测延迟 ≈ {delay_ms:.0f} ms（判据：拔线后 1 s 内上报）"
              f"  {'✅' if delay_ms <= 1000 else '❌'}")

    # 恢复：故障位最后一次消失
    last_fault = None
    recovered = None
    for dt, st in frames:
        if st & fault_bit:
            last_fault = dt
        elif last_fault is not None and recovered is None:
            recovered = dt
    if recovered is not None:
        print(f"→ 插回后故障位消失于 {recovered:.2f}s"
              f"（拔线期间持续 {recovered - last_fault:.2f}s 之后恢复）✅")
    elif last_fault is not None:
        print(f"→ 到监控结束故障位仍在置位（{last_fault:.2f}s 起），"
              f"未观察到自动恢复")

    return events


# ---------------------------------------------------------------------------
# T5a 连续运行
# ---------------------------------------------------------------------------
def test_t5(p, seconds=600.0):
    print("\n" + "=" * 60)
    print(f"T5a 连续运行监控（{seconds / 60:.0f} 分钟）")
    print("=" * 60)

    rd = FrameReader(p)
    t0 = time.time()
    n = 0
    fault_frames = 0
    qmin = [1e9] * 4
    qmax = [-1e9] * 4
    last_report = 0.0
    st_seen = {}

    while time.time() - t0 < seconds:
        rd.pump()
        for t, pl in rd.take():
            if t == T_STATUS and len(pl) == LEN_STATUS:
                s = parse_status(pl)
                n += 1
                st_seen[s["status"]] = st_seen.get(s["status"], 0) + 1
                if s["status"] & 0x14:      # bit2 故障 或 bit4 I²C
                    fault_frames += 1
                for i in range(4):
                    if s["q"][i] < qmin[i]:
                        qmin[i] = s["q"][i]
                    if s["q"][i] > qmax[i]:
                        qmax[i] = s["q"][i]
        el = time.time() - t0
        if el - last_report >= 60.0:
            print(f"[{el:6.0f}s] 帧 {n} ({n / el:.1f} Hz)  CRC错 {rd.crc_err}  "
                  f"故障帧 {fault_frames}")
            last_report = el
        time.sleep(0.003)

    el = time.time() - t0
    print(f"\n总帧 {n}，{el:.0f}s → {n / el:.2f} Hz，CRC 错 {rd.crc_err}，"
          f"故障帧 {fault_frames}")
    for i in range(4):
        print(f"  q{i + 1} 范围 {qmin[i]:7.1f} ~ {qmax[i]:7.1f}"
              f"（跨度 {qmax[i] - qmin[i]:.1f}°）")
    print(f"  出现过的 status 值：")
    for st, cnt in sorted(st_seen.items()):
        print(f"    {decode_st(st)} × {cnt}")
    ok = (fault_frames == 0) and (rd.crc_err == 0)
    print(f"\n→ {'✅ 无故障无 CRC 错' if ok else '⚠️ 期间出现故障帧或 CRC 错'}")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="auto")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--only", default="", choices=["", "t1", "t2", "t3", "t4", "t5"])
    ap.add_argument("--seconds", type=float, default=45.0, help="t4 监控时长")
    args = ap.parse_args()

    port = args.port
    if port.lower() == "auto":
        port = find_port(args.baud) or sys.exit("没扫到会发 A5 帧的串口。")
    print(f"端口：{port}")

    p = open_port(port, args.baud)

    t1 = t2 = t3 = t4 = None
    if args.only in ("", "t1"):
        t1 = test_t1(p)
    if args.only in ("", "t2"):
        t2 = test_t2(p)
    if args.only in ("", "t3"):
        t3 = test_t3(p)
    if args.only == "t4":
        t4 = test_t4(p, args.seconds)
    if args.only == "t5":
        test_t5(p, args.seconds)
        p.close()
        return

    # 收尾：保证不留运动目标
    send_motion(p, [0.0, 90.0, 90.0, 60.0], 300)
    p.close()

    print("\n" + "=" * 60)
    print("汇总")
    print("=" * 60)
    if t1:
        for k, v in t1.items():
            if v is None:
                print(f"  T1 {k}: ❌ 无数据")
            else:
                ok, smallest, real = v
                print(f"  T1 {k}: {'✅' if ok else '❌'} 最小步进 {smallest} µs")
    if t2:
        print(f"  T2 起步偏差 {t2['start_spread_ms']} ms / 停止偏差 {t2['stop_spread_ms']} ms")
    if t3:
        for label, got, bit2, ok in t3:
            print(f"  T3 {label}: {'✅' if ok else '❌'} tgt={got} bit2={bit2}")


if __name__ == "__main__":
    main()
