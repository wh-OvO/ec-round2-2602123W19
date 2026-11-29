# 当前项目层级状态机架构（源码实况）

> 分析日期：2026-11-29
> 范围：`rm_arm` 当前工作区源码。本文只做架构梳理，未修改固件代码。

## 一句话结论

**这个项目有状态机，但不是“一个 enum + 一个大 switch”的经典 HSM。**

当前形态更接近：

> **模块分层 + 一个粗粒度模式字段 + 多个正交子状态 + 安全覆盖层 + 状态位投影**

`if/else` 里确实有很多状态判断，但状态并不只存在于 `if/else` 文本中；它们同时由一组 `uint8_t`、布尔量、时间戳和数组元素显式保存。

## 先回答：不是 X-macro

在 `rm_arm/Core` 中没有发现 X-macro 的典型结构：

- 没有 `#define JOINT_LIST(X) X(...) X(...)` 这类单一列表；
- 没有通过反复重定义 `X(...)` 再 include 同一文件来生成 enum、字符串和表；
- 没有 `FOR_EACH` / `FOREACH` 展开器；
- Core 手写代码中没有用户自定义 `enum` 声明。

现在能确认的是：

1. **协议和状态常量用普通宏**：模式、曲线、标定状态、状态位都是 `#define` 数值，见 [proto.h:133–160](../Core/Inc/proto.h#L133-L160)、[proto.h:207–232](../Core/Inc/proto.h#L207-L232)、[mpu6050.h:147–155](../Core/Inc/mpu6050.h#L147-L155)。
2. **状态字段用 `uint8_t` / 多个布尔标志**：`s_mode`、`s_fault`、`s_sensor_fault`、`s_moving`、`s_dbg`、`s_boot_home_pending`、`s_boot_home_active` 等，见 [proto_app.c:113–174](../Core/Src/proto_app.c#L113-L174)。
3. **关节配置是手写数组表驱动**：`g_arm_joint[]` 在 [arm_cfg.c:47–146](../Core/Src/arm_cfg.c#L47-L146)，`s_timer[]` / `s_channel[]` 在 [arm_pwm.c:31–49](../Core/Src/arm_pwm.c#L31-L49)。它们靠相同顺序人工同步，不是 X-macro 自动展开。

另外，**X-macro 并不排斥 enum**。经典 X-macro 反而经常用同一个列表生成 enum。因此“用了 X-macro，所以不用枚举”在逻辑上不成立。

## 图 1：模块、层级与状态所有权

![当前固件模块与状态分层](state_machine_layers.png)

### 各层到底拥有什么

| 层级 | 真正的状态 | 状态归属 | 源码 |
|---|---|---|---|
| 启动层 | 正常运行 / CDC 文本诊断 | PB0 上电选择 + USB 5 s 是否枚举成功 | [app.c:78–95](../Core/Src/app.c#L78-L95)、[app_startup.c:126–160](../Core/Src/app_startup.c#L126-L160) |
| 协议主模式 | `MANUAL` / `AUTO` / `HOMING` | `s_mode` | [proto_app.c:113–120](../Core/Src/proto_app.c#L113-L120)、[proto_app.c:900–980](../Core/Src/proto_app.c#L900-L980) |
| 运动子状态 | 静止 / 阶跃落目标 / TRAP 插补 / SCURVE 插补 | `s_moving` + `s_profile` + 时间戳 | [proto_app.c:489–605](../Core/Src/proto_app.c#L489-L605) |
| 上电回零 | `PENDING` / `ACTIVE` / 已结束 | `s_boot_home_pending` / `s_boot_home_active` | [proto_app.c:143–153](../Core/Src/proto_app.c#L143-L153)、[proto_app.c:1420–1457](../Core/Src/proto_app.c#L1420-L1457) |
| 安全覆盖 | 急停锁存 / MPU 丢线保持 / 越界提示 / 超时提示 | `s_fault` / `s_sensor_fault` / `s_limit_hit` / `s_to_*` | [proto_app.c:113–120](../Core/Src/proto_app.c#L113-L120)、[proto_app.c:982–1004](../Core/Src/proto_app.c#L982-L1004) |
| 脉宽调试 | 全局调试标记 / 每关节手动占用 | `s_dbg` + `arm_joint.c` 的 `s_manual[j]` | [proto_app.c:1035–1110](../Core/Src/proto_app.c#L1035-L1110)、[arm_joint.c:355–388](../Core/Src/arm_joint.c#L355-L388) |
| J1 闭环 | 闭环 / 手动让位 / 编码器读失败 | `s_manual[0]` / `s_base_fault` / PID 状态 | [arm_joint.c:57–66](../Core/Src/arm_joint.c#L57-L66)、[arm_joint.c:119–225](../Core/Src/arm_joint.c#L119-L225) |
| MPU6050 | 不在线 / 唤醒等待 / 在线 / 失败重试 / 丢失 | `s_present` / `s_sample_valid` / 失败计数 / 时间戳 | [mpu6050.c:74–97](../Core/Src/mpu6050.c#L74-L97)、[mpu6050.c:565–675](../Core/Src/mpu6050.c#L565-L675) |
| MPU 标定 | `IDLE` / `RUNNING` / `DONE` / `ERROR` | `s_cal_state` + `s_cal_reason` | [mpu6050.c:437–559](../Core/Src/mpu6050.c#L437-L559) |
| AS5600 | 有磁铁 / 无磁铁 / 无应答 / 周期重探 | `s_present` + `s_fail_cnt` | [as5600.c:73–93](../Core/Src/as5600.c#L73-L93)、[as5600.c:166–241](../Core/Src/as5600.c#L166-L241) |
| 链路/解析器 | USB ready、TX idle/busy/pending、RX 等待/重同步 | CDC/HAL + parser 内部变量 | [proto_link.c:80–99](../Core/Src/proto_link.c#L80-L99)、[proto_frame.c:112–215](../Core/Src/proto_frame.c#L112-L215) |

## 图 2：主模式、运动、安全与回零转换

![状态转换与命令入口](state_machine_transitions.png)

### 主模式 `s_mode`

```text
上电 / 清故障 / 自动回零完成
                ┌──────────┐
                │  MANUAL  │
                └────┬─────┘
           0x21=1     │     0x21=2
                 ┌────▼─────┐
                 │   AUTO   │──── 0x21=2 ───► HOMING
                 └────▲─────┘                    │
                      │      0x20 / 0x34         │ 0x21=0
                      └──────────────────────────┘
                          HOMING → AUTO
```

要点：

- `MANUAL` 和 `AUTO` 只表示控制模式，**不表示正在运动或静止**。
- `MANUAL/AUTO` 切换本身不会清 `s_moving`；已经开始的轨迹可以继续走完。
- 人工 `0x21=2` 回零完成后**保持 HOMING**，不会自动回 MANUAL。
- 上电自动回零完成后会回 MANUAL，这是另一条专门逻辑。

### 运动子状态

- `IDLE`：`s_moving == 0`。
- `INTERPOLATING`：`TRAP` 或 `SCURVE` 且时长非零，每 5 ms 推进一次。
- `STEP EXECUTED`：`profile == STEP` 或 `dur == 0`，直接写目标，`s_moving` 保持 0。
- 新目标从**当前实际角**重新起算，因此可以打断续接，见 [proto_app.c:479–532](../Core/Src/proto_app.c#L479-L532)。

注意：插补完成不等于 J1 物理收敛。状态位 bit3 还包含 `arm_joint_moving()`，见 [proto_app.c:253–259](../Core/Src/proto_app.c#L253-L259)。

## 命令如何改变状态

| 命令 | 状态效果 | 关键差异 |
|---|---|---|
| `0x20` 关节目标 | 钳位 → 写目标 → 退出 HOMING 回 AUTO → 启动运动 | 越限仍执行钳位后的目标，并借 bit2 提示 |
| `0x34` 笛卡尔目标 | 逆解 → 检查限位 → 写目标 → 启动运动 | 越限直接拒绝，不污染旧目标，回 `0x05` |
| `0x21=0/1` | 改 `MANUAL/AUTO`，清 `s_dbg` 和 pending 回零 | 不主动停止当前插补 |
| `0x21=2` | 写 home 目标并启动 800 ms TRAP 回零 | 不自动退出 HOMING |
| `0x21=3` | 清急停/越界，回 MANUAL | 不自动恢复四路 PWM；传感器故障自行恢复 |
| `0x22=1` | 锁存急停、停插补、hold、关闭四路 PWM | 只能由 `0x21=3` 解锁 |
| `0x31` | 停插补、目标关节置手动、写脉宽、可单路 EN | 其他关节保持；J1 闭环对该关节让位 |
| `0x33 START` | 传感器健康且机械臂静止时启动 5 s 标定 | 标定期间检测到运动或 I²C 失败则 ERROR |

## 状态位只是投影，不是状态机本体

`proto_app_status()` 每次根据内部条件重新拼 bit0~bit5，见 [proto_app.c:231–276](../Core/Src/proto_app.c#L231-L276)。

| bit | 实际计算含义 |
|---|---|
| bit0 AUTO | `s_mode != MANUAL`；因此 HOMING 也会置 AUTO |
| bit1 HOMING | HOMING 模式 + 展示时间/运动条件 |
| bit2 FAULT | 急停 **或** MPU 传感器故障 **或** 最近目标越界 |
| bit3 MOVING | 插补中 **或** J1 尚未收敛 |
| bit4 I2C_FAIL | MPU 故障 **或** AS5600 故障 |
| bit5 TIMEOUT | 目标超时 **或** 心跳超时 |

所以不能拿 `0x10` 的一个 bit 反推唯一内部状态。例如 bit2=1 可能是急停，也可能只是目标被钳位。

## 当前隐式状态容易藏住的问题

### 1. 自动回零 `ACTIVE` 与人工接管可能互相覆盖

`commit_target()` 和 `on_mode()` 只清 `s_boot_home_pending`，没有清 `s_boot_home_active`，见 [proto_app.c:693–711](../Core/Src/proto_app.c#L693-L711)、[proto_app.c:973–979](../Core/Src/proto_app.c#L973-L979)。

但自动回零收尾会直接把 `s_mode` 改成 MANUAL，见 [proto_app.c:1450–1456](../Core/Src/proto_app.c#L1450-L1456)。

因此：**自动回零 ACTIVE 期间收到 `0x20` 或 `0x21=1`，新动作结束后可能又被旧回零状态改回 MANUAL。** 这是多个独立布尔量组合后产生的跨状态干扰。

### 2. 全局调试标记和每关节手动标记可能不一致

`0x21` 只清全局 `s_dbg`，不会遍历清除 `s_manual[j]`；真正交还闭环发生在下一次 `move_start()`。因此可能出现：

- `0x32` 已显示“不在调试”；
- 某个关节实际上仍处于手动占用，J1 闭环没有接管。

相关代码：[proto_app.c:973–979](../Core/Src/proto_app.c#L973-L979)、[arm_joint.c:355–388](../Core/Src/arm_joint.c#L355-L388)。

### 3. bit2 同时表达三种不同语义

急停、MPU 丢线、目标越界都置 bit2，但处理策略完全不同：

- 急停：锁存 + 关闭 PWM；
- MPU 丢线：保持最后脉宽 + 自动恢复（不符合任务书“停止输出”）；
- 越界：继续走钳位后的目标。

上位机如果只按 bit2 做一种处理，就会误判。

### 4. J1 编码器故障是局部故障，不是全局停机

AS5600 读失败会在 `arm_joint` 内置 `s_base_fault`、J1 停转、置 bit4；它不会自动设置协议层的 `s_sensor_fault`。所以 J2/J3/J4 仍可继续运动，**不符合任务书任意 I²C 失败停止运动并置 bit2+bit4 的要求**，见 [arm_joint.c:76–100](../Core/Src/arm_joint.c#L76-L100)、[arm_joint.c:134–155](../Core/Src/arm_joint.c#L134-L155)。

### 5. 超时目前只是告警标志

末尾超时分支只计算 `s_to_target` / `s_to_hb`，没有额外的状态转换或停动作，见 [proto_app.c:1505–1509](../Core/Src/proto_app.c#L1505-L1509)。所以它更像“观察者状态”，不是控制状态机的一层。

### 6. 有一处节拍注释过期

[arm_joint.h:34](../Core/Inc/arm_joint.h#L34) 仍写 `arm_joint_tick()` 每 20 ms；当前主循环实际在 5 ms 插补节拍里调用，见 [proto_app.c:1459–1475](../Core/Src/proto_app.c#L1459-L1475)。这会影响对架构周期表的理解。

## 为什么看起来“全是 If Else”

因为这里把状态拆成了几个维度：

```text
控制模式：MANUAL / AUTO / HOMING
运动状态：s_moving + profile
安全状态：s_fault / s_sensor_fault / limit / timeout
流程状态：boot_home_pending / boot_home_active
调试状态：s_dbg + s_manual[j]
驱动状态：base_fault / mpu_present / cal_state
```

于是同一时刻完全可能同时成立：

```text
s_mode = AUTO
s_moving = 1
s_dbg = 0
s_sensor_fault = 0
s_limit_hit = 1
s_boot_home_active = 1
```

这不是一个 enum 能表达的互斥状态，而是多个状态变量的组合。`if/else` 主要在做三类事情：

1. **守卫**：故障了吗？长度对吗？传感器健康吗？
2. **转换条件**：时间到了吗？模式等于 HOMING 吗？
3. **输出投影**：这个组合应该把哪些 status bit 置起来？

所以“有很多 if/else”不等于“没有状态机”；但它确实说明**状态转换规则没有集中建模，分散在多个处理函数里**。

## 如果以后要显式化，建议怎么改（本文未实施）

目标不是把所有 `if` 都删掉，而是把“状态集合”和“转换规则”显式化：

- 用 enum 表示互斥状态：`app_mode_t`、`motion_state_t`、`mpu_state_t`、`cal_state_t`；
- 保留正交状态：故障原因、每关节占用、传感器健康、PWM 使能不要硬塞进一个大 enum；
- 单独建立 `status projection`，不要把内部状态和协议 bit 混成一个概念；
- 为关键组合增加不变量，例如：
  - `boot_home_pending` 与 `boot_home_active` 不能同时为 1；
  - `s_dbg == 0` 时不应残留未交还的 `s_manual[j]`；
  - 人工接管后旧自动流程不得再覆盖新模式；
- 用状态转换表或集中式 `on_event()` 替代散落的模式修改；
- 保留 X-macro 的可能性用于生成协议常量/字符串/表，但它和 enum 不冲突，也不是当前架构的一部分。
