# rm_arm — STM32F103C8T6 四轴机械臂主控

长理机甲大师电控二轮考核工程。四个关节（底座 / 肩 / 肘 / 夹爪）的角度控制、多轴插补、USB CDC 上报与上位机联调均在本仓库内完成。

> **验收审阅快照：2026-12-04。** J1 标定已完成第一次真实测量：九点 LUT + raw 整体平移 17.2°（`ARM_BASE_RAW_OFFSET`）、软限位 `−145 / +145`、实测硬限位 `−148 / +155`。板上固件仍是 2026-12-04 01:50 镜像（`aa4fd62` + `3ed9d79`，46320 B），**本轮改动未烧录、舵机未上电、无机械运动验收**。本文所有“待复测 / 待补”都不是已通过。

## 验收导航

- [验收资料索引与状态](docs/ACCEPTANCE_REVIEW_2026-11-29.md)：任务书逐项对照、证据边界、P0/P1 缺口。
- [任务书 T0～T5a 缺口清单（2026-12-04）](docs/T0-T5a_缺口清单_2026-12-04.md)：任务书 T0～T5a 逐项落地缺口与补齐顺序。
- [标定与自测工具](tools/)：`arm_probe.py` 抓帧探针 / `verify_lut.py` LUT 离线复算；用法见本文 §4。
- [设计说明 1～2 页（DOCX）](docs/design_spec_5_3_draft_editable_2026-11-29.docx) / [PDF](docs/design_spec_5_3_draft_editable_2026-11-29.pdf)。
- [BOM 与实际花销](COST.md)：物料已知，总花销尚未汇总，待按账单整理。
- [供电与接口安全检查表](docs/power_interface_safety_checklist_draft_2026-11-29.md) / [DOCX](docs/power_interface_safety_checklist_draft_editable_2026-11-29.docx) / [PDF](docs/power_interface_safety_checklist_draft_editable_2026-11-29.pdf)。
- [开发板原理图标注检查表](docs/SCHEMATIC_CHECKLIST_2026-11-29.md)：已确认图片为开发板原理图，截图待重新提供并贴入。
- [AI 使用记录](AI.MD)：按任务书附件三记录。

---

## 1. 验收状态

| 项目 | 当前状态 | 说明 |
|---|---|---|
| T0 板级自检 | **待复测** | 源码已实现；最新 PB0/PC13/USB/USART/PWM 未整套回归 |
| T1 单轴 PWM | **待复测** | 历史有实测；当前 Blue Pill 四路波形未复测 |
| T2 联动与插补 | **待复测** | 200 Hz 与三档曲线已实现并通过数值/主机测试 |
| T3 标定与限位 | **已实测标定 / 待上板复测** | J1 九点 LUT 已按 2026-12-04 第一次真实测量改写：`ARM_BASE_RAW_OFFSET = +17.2f`（raw 整体平移，正向机械硬限位落到平移后的 0°，全行程成为连续区间），raw′ `0→+155`、`27.5→+135`、`66.8→+90`、`120.2→+45`、`166.4→0`、`213.1→−45`、`254.9→−90`、`306.0→−135`、`325.3→−148`；软限位 `−145 / +145`，实测硬限位 `−148 / +155`，实测行程 ≈303°；**本轮改动未烧录、未上板** |
| T4 I²C 姿态 | **部分接受 / 故障策略待整改** | 当前 100 kHz 已与学长沟通接受（任务书原文仍写 400 kHz）；MPU/AS5600 故障策略仍未达到“停止输出 + bit2/bit4”要求 |
| T5a CDC | **待复测** | 历史有长跑/拔插记录；当前版 10 min 与重连未回归 |
| H1 舵机型号 | **已沟通接受** | J2/J3 当前为 MG90S，已与学长沟通接受（任务书原文为四轴统一 SG90），不再列为必须更换项 |
| G1 构建 | **构建通过** | Debug FLASH **46340 B / 70.71%**、RAM **8632 B / 42.15%**；Release FLASH **44072 B / 67.25%**（RAM 同上）；8 套主机单测全 `exit=0`；最新 ELF 未烧录 |
| G2 仓库规范 | **本轮提交并 push `main`** | README / AI.MD / .gitignore / 真实提交历史；30 条历史提交缺尾行，未改写历史；本轮提交并 push `main`（含 12-04 标定与工具） |
| G3/G4 代码与注释 | **可审** | 待评审随机抽查 |
| G5 答辩 | **待评审** | 尚未模拟答辩 |
| D 文档采购 | **不完整** | 金额未汇总、开发板原理图截图与安全检查实测值待补；本轮不需要视频 |
| A1 0x34 逆解 | **已实现 / 待复测** | 臂长已量并写入固件；最新版与 ArmHost 几何模型仍待核对 |
| T5b / T6 / A2 | **未完成** | 本轮不宣称完成 |

---

## 2. 硬件与接线

| 项 | 型号 / 参数 |
|---|---|
| 主控 | STM32F103C8T6 Blue Pill，Cortex-M3 @ 72 MHz，无 FPU |
| 时钟 | HSE 8 MHz ×9 = 72 MHz，USB 48 MHz |
| J1 | SG90 改 360° 连续旋转 + AS5600 外挂闭环 |
| J2 / J3 | 当前为 MG90S 位置型；已与学长沟通接受（任务书原文为 SG90） |
| J4 | SG90 位置型 |
| PWM | TIM2 CH1～CH4，50 Hz，PA0～PA3，500～2500 µs，0.5 µs/步 |
| MPU6050 | I²C1 PB6/PB7，3.3 V，100 kHz；已与学长沟通接受 |
| AS5600 | I²C2 PB10/PB11，3.3 V，100 kHz；已与学长沟通接受 |
| 调试串口 | USART1 PA9/PA10，115200 8N1 |
| USB | PA11/PA12，USB FS CDC |

| 用途 | 引脚 | 备注 |
|---|---|---|
| J1～J4 PWM | PA0 / PA1 / PA2 / PA3 | TIM2 CH1～CH4，No Remap |
| I²C1 SCL/SDA | PB6 / PB7 | 只接 MPU6050，各自上拉到 3.3 V |
| I²C2 SCL/SDA | PB10 / PB11 | 只接 AS5600，各自上拉到 3.3 V |
| KEY | PB0 | 下拉、高有效，按键另一端接 3.3 V |
| LED | PC13 | 板载、低有效 |
| USART1 TX/RX | PA9 / PA10 | 仅 3.3 V TTL |
| USB D−/D+ | PA11 / PA12 | 原生 USB CDC |
| SWDIO/SWCLK | PA13 / PA14 | ST-Link 另接 GND，不接目标供电 |

> **供电红线**：舵机使用独立 5 V（现场为 12 V → MP1584 → 5 V），与主控仅共地；禁止从 Blue Pill 3.3 V / 5 V 引脚取电驱动舵机。传感器只接 3.3 V。详细接线见 [接线与实物数据流](docs/接线与实物数据流.md)。

---

## 3. 工具链与构建

| 工具 | 版本 |
|---|---|
| STM32CubeMX | 6.12.1-RC4 |
| STM32CubeCLT | 1.22.0 |
| arm-none-eabi-gcc | 14.3.1 |
| CMake | 4.3.1 |
| Ninja | 1.13.2 |
| STM32CubeProgrammer | 2.23.0 |

| 预设 | 优化 | 当前源码构建结果 |
|---|---|---|
| Debug | `-Og` | FLASH **46340 B / 70.71%**，RAM **8632 B / 42.15%**（64 KB / 20 KB 容量） |
| Release | `-O2` | FLASH **44072 B / 67.25%**，RAM **8632 B / 42.15%**（64 KB / 20 KB 容量） |

在 `rm_arm/` 目录执行：

```powershell
$clt = 'D:\STM32CubeCLT_1.22.0'
$env:PATH = "$clt\CMake\bin;$clt\Ninja\bin;$clt\GNU-tools-for-STM32\bin;" + $env:PATH

cmake --preset Debug
cmake --build --preset Debug --clean-first
cmake --preset Release
cmake --build --preset Release --clean-first
```

产物：`build/Debug/rm_arm.elf`、`build/Release/rm_arm.elf`。`build/` 与编译产物已被 [.gitignore](.gitignore) 排除。

烧录（需用户明确授权，接线检查通过后进行）：

```powershell
STM32_Programmer_CLI -c port=SWD -w build\Debug\rm_arm.elf -v -rst
```

---

## 4. 标定与自测工具

`tools/` 下是本轮 J1 标定与复核用的辅助脚本：只读写串口和源码，不改固件行为；标定结论仍以上板复测为准。

| 工具 | 用法 | 说明 |
|---|---|---|
| `tools/arm_probe.py` | `python tools/arm_probe.py status\|zero\|lut --port COM5` | 抓 `0x10` 状态帧的串口探针。`status`：当前四轴 q / tgt、pitch、status 位、帧率、CRC 错计数；`zero`：T3 断电重启后的零位复现；`lut`：J1 逐点标定，需跑在打开 `ARM_BASE_DIAG_RAW=1` 的固件上才能读到 raw。**先关 ArmHost** —— 同一个 COM 口不能两处同时打开 |
| `tools/verify_lut.py` | `python tools/verify_lut.py` | 离线复算 `arm_base_cal.c` 的 LUT + `ARM_BASE_RAW_OFFSET`：当前 11 个标定点误差 **0.00**、单调递减、接缝（raw 359.9 ↔ 0.1）差 **0.15°**、超差 **0** |
| `tools/_fix_comments.py` | 一次性脚本 | 注释同步（`−180` 口径 → 实测 `−145`），已执行完毕，仅作留痕 |
| `tools/verify_a.py` | `python tools/verify_a.py --port COM5 [--only t1\|t2\|t3]` | A 类实测：T1 脉宽分辨率、T2 四轴同起同停、T3 越界钳位。量的是固件算出的 CCR（`0x32` 回读）、状态位与时间戳，**舵机可以不通电**。复用 `arm_probe.py` 的建帧与解析 |

原始采集留在 `tools/calib_out/`：`trace_20261204_2153.csv`（240 s 原始角采样，474 行，raw 156.2 → 176.2）、`lut_measured_2026-12-04.csv`（第一轮手记的 7 点 raw，与最终采用表相差 2～14°，**不是**当前 LUT 的数据源，仅作精度披露留证）。

标定口径（详见 [§10](#10-已知限制与未检验项) 第 1 条）：九点表来自目测 45° 网格（手机 + 照片比对），0° 位复测 149.2 / 148.4（相差 0.8°），单点绝对精度约 ±7°；本轮全部改动**未烧录、未上板**，舵机电源未开。

---

## 5. 启动与日志模式

### 正常模式（PB0 低电平）

1. PB0 保持断开，插入原生 USB；
2. 立即执行 AS5600/MPU6050 自检并启动四路 PWM；
3. 启动文本只走 USART1 PA9/PA10，115200 8N1；
4. USB CDC 只运行 50 Hz 二进制协议；串口助手看到“乱码”是二进制帧的正常表现；
5. ArmHost 与串口助手不能同时占用同一个 COM。

### PB0 上电文本诊断

1. 按住 PB0，再复位或重新上电；
2. 最多等待 USB 枚举 5 s；
3. 枚举成功后打开 CDC COM，UTF-8，输出完整自检与持续状态；
4. 此模式**不启动 PWM、不启动二进制协议**；
5. 5 s 未枚举则回正常启动；退出时先松开 PB0，再复位一次。

模式只在上电/复位时采样；运行中按 PB0 仍只翻转 LED。

---

## 6. 协议实现

定长二进制帧：`0xA5 | type | len | payload | CRC8`。多字节小端序；CRC-8 多项式 `0x07`，初值 `0x00`，不反射，输出不异或。

| 类型 | 名称 | 方向 | 载荷 | 说明 |
|---|---|---|---|---|
| `0x10` | 状态上报 | 设备→主机 | 19 B | 四轴实际/目标角、pitch、status，50 Hz |
| `0x20` | 目标角 | 主机→设备 | 11 B | 四轴目标 + 时长 + profile；越限钳位 |
| `0x21` | 模式 | 主机→设备 | 1 B | 0 手动 / 1 自动 / 2 回零 / 3 清故障 |
| `0x22` | 急停 | 主机→设备 | 1 B | 1：停插补、hold、关闭四路 PWM、锁故障 |
| `0x23` | 心跳 | 双向 | 1 B | 1 Hz；3 s 超时置 bit5 |
| `0x24` | 版本 | 双向 | 2 B | 连接时查询 |
| `0x30` | 传感器 | 双向 | 1 / 17 B | MPU6050 六轴、温度、pitch、状态 |
| `0x31` / `0x32` | 脉宽调试 / 回读 | 双向 | 4 B / 1、9 B | 标定与单路 PWM 调试 |
| `0x33` | 陀螺零偏 | 双向 | 1 / 9 B | 5 s 标定 |
| `0x34` | 笛卡尔目标（A1） | 主机→设备 | 9 / 1 B | 00 成功 / 02 不可达 / 03 底座奇异 / 04 肩轴奇异 / 05 越限 / 06 故障 |

状态位：bit0 非 MANUAL；bit1 回零/显示条件；bit2 急停或 MPU 故障或限位提示；bit3 插补中或 J1 未收敛；bit4 MPU/编码器故障；bit5 目标或心跳超时。

---

## 7. 插补、控制与故障策略

- 插补/关节控制：**5 ms / 200 Hz**；状态上报：**20 ms / 50 Hz**；PWM：**50 Hz**。
- 四轴共用同一 `s(τ)`：`q_j = q0_j + (qT_j−q0_j)·s(τ)`。
- `profile=0` 或时长为 0：直接阶跃；`1`：梯形，加减速比例 0.2；`2`：S 曲线 `6τ^5−15τ^4+10τ^3`。
- 新目标从当前实际角重新起算，可打断续接；每轮最多补 3 拍。
- J1 PID：Kp=3.0、Ki=1.0、Kd=0、Δt=5 ms、死区 1.5°、静止阈值 2.0°、输出限幅 200 µs。
- 急停 `0x22=1` 关闭四路 PWM；`0x21=3` 只清故障，不自动恢复 PWM。
- MPU 丢线当前停插补但保留最后 PWM，恢复后不自动续跑；**不符合任务书“停止输出”**，需整改并复测。
- AS5600 读失败当前只停 J1、置 bit4，J2～J4 可继续；**不符合任务书“任意 I²C 读失败 1 s 内停止运动并置 bit4+bit2”**，需整改并复测。
- 完整说明见 [设计说明](docs/design_spec_5_3_draft_2026-11-29.md)。

---

## 8. 测试

主机单测不依赖 HAL：

```powershell
gcc -I Core/Inc tests/proto_selftest.c Core/Src/proto_frame.c -o tests/proto_selftest.exe
gcc -std=c11 -Wall -Wextra -Wpedantic -O2 -ffp-contract=off -I Core/Inc tests/pid_selftest.c Core/Src/arm_pid.c -o tests/pid_selftest.exe
gcc -std=c11 -Wall -Wextra -Wpedantic -O2 -ffp-contract=off -I Core/Inc tests/arm_base_cal_selftest.c Core/Src/arm_base_cal.c -lm -o tests/arm_base_cal_selftest.exe
```

本机若 `gcc` 不在 PATH，可显式使用 `C:\Users\Lenovo\tools\mingw64\bin\gcc.exe`；不要把 MinGW 混进 STM32 的 ARM 工具链 PATH。

| 测试 | 条数 |
|---|---:|
| 协议 CRC / 组帧 / 解帧 | 28 |
| PID 回归与边界 | 40 |
| J1 九点 LUT 与限位 | 25 |
| 球坐标逆解 | 33 |
| 笛卡尔逆解交叉验证 | 16 |
| 笛卡尔→球坐标 | 53 |
| 0x34 全链路网格 | 1622 |
| PID 闭环仿真 | 8 组 |

2026-11-29 已从提交 `9b95e8c` 导出干净归档重跑：Debug/Release `--clean-first` 构建通过，8 套主机测试全部通过；这是构建/主机验证，不代表已烧录或上板。2026-12-04 在工作区（含未提交改动）重跑：8 套仍是 **28 / 40 / 25 / 16 / 33 / 53 / 1622 / 8** 全 `exit=0`，其中 `arm_base_cal_selftest` 由 21 增至 25；**未烧录、未上板**。

---

## 9. 演示视频

> 用户已确认本轮不需要演示视频，因此不录制、不提交，也不再列为待补项。若后续评审另行要求，再按任务书补录。

---

## 10. 已知限制与未检验项

1. J1 九点 LUT 已按 2026-12-04 实测改好（2026-11-29 那张七点反推表作废，raw 由旧线性模型反推，与实测最大偏差 14°），**未烧录**；基准是目测 45° 网格（手机 + 照片比对），**单点绝对精度约 ±7°**，第一轮手记（`tools/calib_out/lut_measured_2026-12-04.csv`）与最终采用表相差 2～14° 已披露；断电零位复现（`arm_probe.py zero`）未测。
2. 急停失能改动只完成编译/主机测试，未上板验证；SG90 失能后可能下垂。
3. 两路 I²C 当前为 100 kHz，**已与学长沟通接受**；任务书原文仍写 400 kHz，验收时按沟通口径说明即可，不再作为必须整改项。
4. MPU 丢线保留最后 PWM、AS5600 失败只停 J1 且只置 bit4，**仍未满足任务书停止输出/bit2+bit4 语义**；需整改代码并复测。
5. J2/J3 当前为 MG90S，**已与学长沟通接受**；保留实际型号，不再要求更换为 SG90。
6. 臂长已量并写入 [arm_cfg.h:384–435](Core/Inc/arm_cfg.h#L384-L435)：`L1=43 mm`（肩→肘）、`L2=105 mm`（肘→夹爪中心，含夹爪）。其他具体尺寸尚未测量；ArmHost 的 `105/95/42/44` 几何模型仍待核对，0x34 末端 mm 暂不能直接当真值。
7. 总花销尚未汇总、开发板原理图截图与安全检查实测值仍缺；本轮不需要演示视频。
8. T5b、T6、A2 未完成；现状状态转换图仅是补充材料。
9. AI 记录中 30 条历史提交缺 `AI:/Verified:` 尾行；已如实披露，不为补标改写历史。本轮提交并 push `main`，远端与本地提交一致。

---

## 11. AI 使用记录

见 [AI.MD](AI.MD)。涉及 AI 辅助的提交 message 末尾带 `AI:` / `Verified:`；检索：

```powershell
git log --grep="^AI:"
```
