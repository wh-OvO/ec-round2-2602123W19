# 5.3 设计说明（草稿）

> 日期：2026-11-29
> 状态：**草稿，不可直接作为终稿**。缺实际花销、开发板官方原理图/截图、实测安全检查值与实测臂长。J2/J3 当前为 MG90S、I²C 为 100 kHz、两路传感器故障策略未达到任务书要求，均为已知不符合项，不能仅靠改文档消除。
> T6：未完成形式化四态状态机；本文不宣称 T6 达标。现状状态转换图仅作补充材料。
> 可编辑源稿：[design_spec_5_3_draft_editable_2026-11-29.docx](design_spec_5_3_draft_editable_2026-11-29.docx)；带文字层 PDF：[design_spec_5_3_draft_editable_2026-11-29.pdf](design_spec_5_3_draft_editable_2026-11-29.pdf)。

## 1. 系统框图

![系统框图](system_block_diagram.png)

- 控制与通信：ArmHost ↔ USB CDC ↔ STM32F103C8T6。
- 执行：TIM2 CH1～CH4 → PA0～PA3 → J1～J4，50 Hz PWM。
- 传感：MPU6050 接 I²C1 PB6/PB7；AS5600 接 I²C2 PB10/PB11；当前均为 100 kHz，**不符合任务书 400 kHz 要求**。
- 调试：PB0 KEY、PC13 LED、USART1 PA9/PA10、SWD PA13/PA14。
- 供电：传感器/数字 3.3 V；舵机独立 5 V；仅共地。现场舵机侧为 12 V → MP1584 → 5 V。
- 接口依据：[接线与实物数据流.md:8–45](接线与实物数据流.md#L8-L45)。

## 2. 插补算法与参数

![插补算法与参数](interpolation_algorithm.png)

### 2.1 核心方法

设轨迹时长为 `T`，归一化时间 `τ=t/T`，四轴位置为：

```text
q_j(t) = q0_j + (qT_j - q0_j) × s(τ)
v_j(t) = Δq_j × (ds/dτ) × 1000 / T[ms]
```

四轴共用同一个 `s(τ)`，因此同时出发、同时到达。新目标的 `q0_j` 取当前实际角，实现打断续接。

- STEP：`profile=0` 或 `T=0`，直接写终点，`s_moving=0`。
- TRAP：加减速比例 `r=0.2`；速度为梯形，位置为抛物线段+直线段+抛物线段。
- SCURVE：`s=6τ^5-15τ^4+10τ^3`，起止速度与加速度均为 0。
- 未知 profile 降级 TRAP。

源码：[proto_app.c:357–477](../Core/Src/proto_app.c#L357-L477)、[proto_app.c:489–605](../Core/Src/proto_app.c#L489-L605)。

### 2.2 参数

| 项目 | 当前值 |
|---|---|
| 插补/关节控制周期 | 5 ms / 200 Hz |
| 状态上报 | 20 ms / 50 Hz |
| 舵机 PWM | 20 ms / 50 Hz |
| TRAP 加减速比例 | 0.2 |
| 回零轨迹 | 800 ms，TRAP |
| 上电回零延迟/最短显示 | 500 ms / 500 ms |
| 丢拍补偿 | 每轮最多补 3 拍 |
| J1 PID | Kp=3.0，Ki=1.0，Kd=0，Δt=5 ms |
| J1 死区/静止阈值 | 1.5° / 2.0° |
| J1 输出限幅/积分限幅/最小出力 | 200 µs / 25 µs / 35 µs |
| J1 前馈 | 当前关闭 |

参数来源：[arm_cfg.h:173–261](../Core/Inc/arm_cfg.h#L173-L261)、[arm_cfg.h:347–373](../Core/Inc/arm_cfg.h#L347-L373)。

## 3. 优先级与关键取舍

![优先级与调度](priority_scheduling.png)

- 裸机单循环，无 RTOS；USB 中断只维护收发环，不直接写 PWM。
- 实际顺序：MPU 健康检查 → 传感器故障保护 → 收帧/dispatch → 上电回零 → 5 ms 插补/关节 tick → 20 ms 状态/1 Hz 心跳 → 超时标志。
- 功能优先级：安全保护 > 命令/模式转换 > 周期控制 > 遥测/日志。
- 新目标可打断旧轨迹；急停立即停；状态帧只反映状态，不拥有状态。
- 5 ms 是硬节拍，I²C/通信不得无限等待；落后最多补 3 拍，再丢拍追平。
- timeout 当前只置 bit5，不直接停机。

### 故障策略

| 情况 | 当前策略 |
|---|---|
| 急停 `0x22=1` | 停插补、hold、关闭四路 PWM；`0x21=3` 只解锁，不自动恢复 PWM |
| MPU 丢线 | 当前停插补、保持最后脉宽；恢复健康后不自动续跑。**未达到任务书“停止输出”，需整改** |
| AS5600 读失败 | 当前 J1 当拍停转、置 bit4；J2～J4 可继续。**未达到任意 I²C 失败 1 s 内停止运动并置 bit4+bit2，需整改** |
| `0x20` 越限 | 钳位后执行，bit2 提示 |
| `0x34` 越限 | 拒绝并回 `0x05`，不污染旧目标 |

## 4. 采购清单与实际花销（待填）

金额账单位于 [COST.md](../COST.md)，目前均为“待填”。以下**不得填写估算值冒充实付**。

| 物料 | 型号/规格 | 数量 | 用途 | 单价（元） | 实付（元） | 试错/返工支出（元） |
|---|---|---:|---|---:|---:|---:|
| 主控板 | STM32F103C8T6 Blue Pill | 1 | 控制/通信 | 待填 | 待填 | 待填 |
| 舵机 | 当前 J1/J4 SG90、J2/J3 MG90S（不符合统一 SG90 要求） | 4 | 机械臂 | 待填 | 待填 | 待填 |
| 磁编码器 | AS5600 | 1 | J1 角度反馈 | 待填 | 待填 | 待填 |
| IMU | MPU6050 | 1 | 倾角/安全态 | 待填 | 待填 | 待填 |
| 舵机电源 | 12 V→MP1584→5 V（现场） | 1 套 | 独立供电 | 待填 | 待填 | 待填 |
| 线材/电阻/电容 | 含重复采购与返工 | 若干 | 接线/上拉/去耦 | 待填 | 待填 | 待填 |
| 其他 | USB 线、排针、连接器、保险丝/TVS 等 | 待填 | 待填 | 待填 | 待填 | 待填 |
| **合计** |  |  |  |  | **待填** | **待填** |

## 5. 附件与缺口

- 《供电与接口安全检查表》草稿：[power_interface_safety_checklist_draft_2026-11-29.md](power_interface_safety_checklist_draft_2026-11-29.md) / [可编辑 DOCX](power_interface_safety_checklist_draft_editable_2026-11-29.docx) / [带文字层 PDF](power_interface_safety_checklist_draft_editable_2026-11-29.pdf)。
- 现状状态转换图（补充，非 T6 完成证明）：[state_machine_transitions.png](state_machine_transitions.png)。
- 模块/状态分层图：[state_machine_layers.png](state_machine_layers.png)。
- 原理图截图仍缺，标注要求见 [SCHEMATIC_CHECKLIST_2026-11-29.md](SCHEMATIC_CHECKLIST_2026-11-29.md)。
- 任务书逐项状态与缺口见 [ACCEPTANCE_REVIEW_2026-11-29.md](ACCEPTANCE_REVIEW_2026-11-29.md)。

提交前必须补齐：

1. 实际单价、实付、试错/返工金额。
2. 所选开发板的官方原理图 PDF 或官方链接，并截图标注 VBUS、5V、3V3、NRST、BOOT0 与本工程 IO。
3. 安全检查表实测值：各轨电压/电流、空闲 I²C 电平、上拉、保护器件、上电顺序。
4. 实测臂长，并与 ArmHost 几何参数核对；当前固件 `L1=43/L2=105` 与上位机 `105/95/42/44` 尚未统一。
5. 最新固件上板回归结果；当前七点 LUT、急停失能和新接线仍未完成整套复测。
