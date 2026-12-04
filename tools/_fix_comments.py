# -*- coding: utf-8 -*-
"""
2026-12-04 一次性注释同步脚本（已执行完毕，仅作留痕，不要重复运行）。
注意：下面 OLD 字符串是**当时的旧口径**（−180~+145、七点 LUT），NEW 才是现行口径。
把 J1 限位从 −180 更新为实测 −145 时，同步更新各处注释。"""
import io

EDITS = [
    ("Core/Src/arm_joint.c",
     "   * 底座行程是**一条弧**（−180 ~ +145），不是圆环。圆环才需要 wrap，弧不需要；",
     "   * 底座行程是**一条弧**（实测硬限位 −148 ~ +155，软限位 −145 ~ +145），\n"
     "   * 不是圆环。圆环才需要 wrap，弧不需要；"),
    ("Core/Src/proto_app.c",
     "/* J1 的限位是 **home = 0、−180 ~ +145**；AS5600 的接缝处理收在标定模块内。",
     "/* J1 的限位是 **home = 0、−145 ~ +145**（2026-12-04 实测硬限位 −148~+155，\n"
     " * 两端留余量后的真实可达范围）；AS5600 的接缝处理收在标定模块内。"),
    ("Core/Src/proto_app.c",
     "   * J1 与上位机同坐标系（home = 0、−180~+145），原样上报。 */",
     "   * J1 与上位机同坐标系（home = 0、−145~+145），原样上报。 */"),
    ("Core/Src/proto_app.c",
     "     /* J1 和上位机同坐标系（home = 0、−180~+145），原样收，只做钳位。",
     "     /* J1 和上位机同坐标系（home = 0、−145~+145），原样收，只做钳位。"),
    ("Core/Src/proto_app.c",
     "   * 而 arm_cfg.c 里 J1 是 **−180 ~ +145**。不绕的后果：",
     "   * 而 arm_cfg.c 里 J1 是 **−145 ~ +145**。不绕的后果："),
]

for path, old, new in EDITS:
    s = io.open(path, encoding="utf-8").read()
    if old not in s:
        print("MISS:", path, "|", old[:40])
        continue
    io.open(path, "w", encoding="utf-8", newline="").write(s.replace(old, new, 1))
    print("ok:", path, "|", old[:34])
