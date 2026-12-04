/**
  ******************************************************************************
  * @file    proto_app.c
  * @brief   T5a 应用层实现
  ******************************************************************************
  * @note    设计取舍（都在注释里写清，评审问起来能直接答）：
  *
  *          1) 不用 TIM 中断做节拍，而是用 HAL_GetTick()。
  *             正本 §5 要求"设备侧以 1ms 定时器计时"，SysTick 就是 1ms 定时器，
  *             已经满足；省掉一个中断，也就省掉一整类中断时序 bug。
  *
  *          2) 急停 = **停插补 + 关闭四路 PWM + 故障锁存**。
  *             2026-11-29 用户明确确认按协议"立即停止输出"实现：SG90 没有
  *             使能脚，停脉冲会失去保持力矩，机械臂可能下垂，这是已确认的取舍。
  *             清除故障只解锁，不自动恢复 PWM；后续 0x20 / 0x21=2 启动动作，
  *             或 0x31 显式置 EN 时，才由对应路径重新开启输出。
  *
  *          3) 手动模式下不判 0x20 超时。
  *             手动模式本来就不该有连续目标流，按正本字面判会导致一进手动就报超时。
  *
  *          4) **T2 插补器就在本文件里**，不另开文件。
  *             因为它和协议状态强耦合：起点终点就是 s_tgt_x10，节拍就是上报周期。
  *             拆出去反而要来回传一堆状态。四轴共用同一个进度 s，所以同时出发同时到达。
  *
  *          5) 插补器只产生"角度"，不管怎么执行。
  *             底座是 360° 连续舵机（脉宽 = 转速），要靠 arm_joint.c 闭环去追 ——
  *             这一层的差异被 arm_joint 挡住了，本文件里看不到。
  *
  *          6) **传感器故障（T4）也关闭四路 PWM**，与急停同一取舍。
  *             任务书 T4 的判据原文是"1 秒内**停止输出**"，不是"停止运动"；
  *             只 hold 脉宽的话舵机继续收 50Hz 脉冲，输出并没有停。
  *             这条由 MPU6050_LOSS_CUT_OUTPUT 控制（默认 1 = 按任务书）。
  *             代价与急停相同：MG90S 没有使能脚，停脉冲就失去保持力矩，
  *             J2/J3/J4 会因重力下垂；J1 是竖直轴底座，只会停转不会掉。
  *             恢复后**不自动重新使能**，要等新的 0x20 / 0x21=2 / 0x31 显式 EN ——
  *             这是协议"恢复需重新下发"的语义，也让手臂不会突然自己动起来。
  ******************************************************************************
  */

#include "main.h"           /* HAL_GetTick() */
#include "proto_app.h"
#include "proto.h"
#include "proto_link.h"
#include "arm_cfg.h"
#include "arm_pwm.h"
#include "arm_joint.h"      /* T2: 关节执行层（底座闭环 / 其余直通） */
#include "mpu6050.h"        /* T4: 姿态传感器（pitch / 0x30 / 0x33） */
#include "kin_scs.h"        /* A1: 球坐标逆解（(θ,d,α) → J1/J2/J3），验收走这套 */
#include "kin_c2s.h"        /* A1: 笛卡尔 → 球坐标 的变换（0x34 入口的第一段） */

/* ---- 时间参数 ----
 *
 * 每个数都写明“为什么是它”，改之前先看这里的约束。
 *
 *   APP_REPORT_MS          50Hz，正本要求 20~50Hz。上限卡 50Hz 是因为 CDC 是单缓冲，
 *                          再快就有丢帧风险；而 0x10 才 19B，50Hz 看曲线足够了。
 *                          下面两个 #error 强制它是 ARM_INTERP_TICK_MS 的整数倍。
 *   APP_HB_TX_MS           我们自己发心跳 1Hz。对端判超时是 3s，等于连丢 3 个才报，
 *                          不会因为一次 USB 抖动就误报故障。
 *   APP_TGT_TIMEOUT_MS     正本 §5：3 秒没收到 0x20 → bit5。只在**非手动**模式判
 *                          （手动模式本来就不该有连续目标流，按字面判会一进手动就报超时）。
 *   APP_HB_TIMEOUT_MS      正本 §5：3 秒没收到心跳 → bit5。
 *   APP_HOMING_SHOW_MS     只干一件事：让 0x10 的 bit1「正在回零」**至少亮 500ms**，
 *                          否则自动回零在 50Hz 的上位机上看就是闪一下，人眼看不见。
 *                          ⚠️ 它**不是**"回零要多久"——回零时长是 arm_cfg.h 的
 *                          ARM_HOMING_MS（800ms），两者别混。
 *                          ⚠️ 它**也不是**"回零完成"的判据：完成条件是"插补停了 &&
 *                          执行层也不动了"（见 proto_app_poll() 的 1.6 段），时间只是下限。
 *                          ⚠️ 老注释写的"无编码器，只能估"已经过时：底座现在有 AS5600
 *                          在实测；但 J2/J3/J4 是**位置型**关节，它们的"实测角"其实
 *                          是 CCR 反算出来的，并不比命令值多一个 bit 的信息 ——
 *                          所以整体仍然谈不上"闭环到位"，这个下限该留。
 *   APP_BOOT_HOME_DELAY_MS 上电后等 500ms 再自动回零（T3）。等的是三件事：
 *                          ① AS5600 上电 + I²C1 第一次读数稳定（读不到会返回 −100/−200 哨兵）
 *                          ② 位置型关节的脉冲已经由 arm_pwm 的 power_on_us() 先写成零位了，
 *                             再等一拍让它真的到位
 *                          ③ USB 枚举完，别在上位机还没连上时自己先动起来
 *                          演示期曾试过放宽到 1500ms，发现拍打来自上电写 home 本身，
 *                          延迟只是把 bit1 推后，已按用户要求滚回 500ms。
 *                          底座那一路是 VEL 关节（360° 连续舵机），回零靠 PID 去追，
 *                          所以"500ms 之后**开始**" ≠ "500ms 之后**到位**"，
 *                          到位由 800ms 的插补保证。
 */
#define APP_REPORT_MS        20u      /* 状态帧周期：20ms = 50Hz（正本要求 20~50Hz） */
#define APP_HB_TX_MS         1000u    /* 我们自己发心跳的周期：1Hz */
#define APP_TGT_TIMEOUT_MS   3000u    /* 正本 §5：3 秒没收到 0x20 */
#define APP_HB_TIMEOUT_MS    3000u    /* 正本 §5：3 秒没收到心跳 */
#define APP_HOMING_SHOW_MS   500u     /* bit1「正在回零」至少亮这么久（**不是**回零时长） */
#define APP_BOOT_HOME_DELAY_MS 500u   /* T3：上电后等这么久再自动回零 */
/* MPU6050 丢线宽容时间（可选模式 MPU6050_REQUIRED==0 才用）。
 *
 * 背景：MPU 只报 pitch / 做故障检测，不参与运动学。线松时 200ms 就停整臂太敏感：
 * 接触抖一下，插补就停、还要上位机重发 0x20，机械臂看起来像“卡死”。
 *
 * 策略：
 *   丢线 200ms（MPU6050_LOST_MS）→ 只置 bit4，不停；
 *   连续丢线 200 + 700 = 900ms → 才置 bit2、停插补、hold。
 * 这样短抖能自己过去；真拔线仍在 T4 要求的 1 秒内进入安全态（留 100ms 余量）。
 * 严格模式 MPU6050_REQUIRED==1 不走这条，仍然 200ms 立即停。 */
#define APP_MPU_STOP_DELAY_MS 700u

/* 传感器故障时是否**关闭四路 PWM 输出**（A 类缺口 A-1，T4 判据「1 秒内停止输出」）。
 *
 *   1 = 关四路输出（默认，按任务书 T4 的判据原文）
 *   0 = 老行为：只停插补 + hold 最后脉宽（演示期不想让机械臂下垂时用）
 *
 * 判据原文是"停止**输出**"，不是"停止运动"。只把目标冻住、脉宽照发，
 * 舵机仍然每 20ms 收到一次脉冲、仍然在用力保持 —— 那不是停止输出。
 *
 * ⚠️ 代价（答辩必须主动说明，别当成 bug 被问住）：
 *    SG90/MG90S 都没有使能脚，**停脉冲 = 失去保持力矩**，J2/J3/J4 会因重力
 *    下垂，夹爪里的工件可能直接掉下来。这正是任务书要的安全态：宁可让手臂
 *    掉下去，也不要在一个"传感器数据不可信"的状态下继续受控运动。
 *    J1 是竖直轴底座，关输出只会停转，不会掉。
 *    急停（on_estop）本来就是同一取舍，plan.md §4 已记录。
 *
 * ⚠️ 恢复路径：本宏只负责"关"，**不负责"开"**。传感器插回去后 s_sensor_fault
 *    自动清 0，但四路输出保持关闭，直到 0x20 / 0x21=2 回零 / 0x31 显式 EN
 *    走到 move_start()（那里有 arm_output_enable(j,1)）才重新打开。 */
#ifndef MPU6050_LOSS_CUT_OUTPUT
#define MPU6050_LOSS_CUT_OUTPUT  1
#endif

/* 插补和上报现在是**两个独立节拍**，不再是同一个 20ms。
 *
 * 以前两者绑死，因为插补一拍就顺便上报一拍，写起来简单。
 * 但任务书 T2 要求插补 ≥200Hz（5ms），而 0x10 只要 20~50Hz，只好拆开：
 *     ARM_INTERP_TICK_MS  5ms  → interp_tick() + arm_joint_tick()，**不出帧**
 *     APP_REPORT_MS      20ms  → send_status()，**不推进插补**
 *
 * 拆开之后 0x10 里报的 act 仍然是本拍最新的值：interp 每 5ms 更新一次目标，
 * 比 20ms 更密，"报的是隔拍旧值"那个老问题不会回来。 */
#if (APP_REPORT_MS < ARM_INTERP_TICK_MS)
#  error "状态帧周期不能短于插补周期"
#endif
#if ((APP_REPORT_MS % ARM_INTERP_TICK_MS) != 0)
#  error "状态帧周期必须是插补周期的整数倍，否则 0x10 的节拍会抖"
#endif

/* 为什么不再给 1000/20、1500/20 加 #error：
 * 这两个整除关系只影响“撞拍相位”，不影响正确性。心跳和状态帧撞在同一拍，
 * 最坏只是心跳晚 1~2ms 补发；上电延迟更不是“每 N 个状态帧做一次”的包含关系，
 * 它只是一个独立倒计时。把它们写成硬约束，反而把“撞拍”从巧合变成必须。 */

/* ==========================================================================
 * 状态变量总览（单位 / 归属写清楚，免得又混）
 *
 *   变量              单位    谁拥有     说明
 *   ----------------  ------  --------  --------------------------------
 *   s_tgt_x10[]       0.1°    协议层    最终目标角，**唯一的目标真值**
 *   s_q_from[]        度      插补器    本段起点（开始走那一刻的快照）
 *   s_dur_ms          ms      插补器    本段总时长
 *   s_ms_move0        ms      插补器    本段开始时刻
 *   s_moving          —       插补器    1 = 正在插补
 *   arm_joint_get_deg 度      执行层    当前实际角（底座是编码器实测）
 *
 *   为什么 s_tgt_x10 用 0.1° 而 s_q_from 用度，不是笔误：
 *   0.1° 是**协议线上的格式**（0x20 载荷里就是 int16 的 0.1°），
 *   度是**物理量**。换算只发生在插补器这一处，别的地方各自保持本来的单位。
 * ========================================================================== */

/* ---- 协议层 ---- */
static int16_t  s_tgt_x10[ARM_JOINT_NUM];   /* 目标角，单位 0.1° */
static uint8_t  s_mode;                     /* PROTO_MODE_xxx */
static uint8_t  s_fault;                    /* 故障态（急停），只能 0x21=3 清 */
static uint8_t  s_sensor_fault;             /* T4: MPU6050 丢线/故障（与急停分开，可自恢复） */
static uint8_t  s_i2c_fail;                 /* T4: 当前传感器失效（写进 bit4；底座那路在 arm_joint 内部） */
#if (MPU6050_REQUIRED == 0)
static uint8_t  s_mpu_bad_timing;           /* 1 = s_ms_mpu_bad 已开始计时（不能用 0ms 当哨兵） */
static uint32_t s_ms_mpu_bad;               /* 本次连续丢线的起点，配合 APP_MPU_STOP_DELAY_MS */
#endif
static uint8_t  s_to_target;                /* 0x20 超时 */
static uint8_t  s_to_hb;                    /* 心跳超时 */

/* ---- 插补器（T2） ---- */
static float    s_q_from[ARM_JOINT_NUM];    /* 本段起点，单位「度」 */
static uint16_t s_dur_ms;                   /* 本段总时长，单位 ms */
static uint32_t s_ms_move0;                 /* 本段开始时刻 */

/* 本拍的时间戳。**整个 proto_app_poll() 调用树只读一次时钟**，
 * 除 proto_app_init()/proto_app_poll() 开头取快照、以及对外 proto_app_status()
 * 包装外，一律用它，不许再直接调 HAL_GetTick()。
 *
 * ★ 为什么非得这样：
 *   move_start() 若自己调 HAL_GetTick() 盖 s_ms_move0，而 interp_tick()
 *   用的是本拍开头缓存的 now。同一拍后半段才调 move_start 的话，
 *   HAL_GetTick() 已经比 now 大 1~2ms（中间隔着 mpu6050_tick 的 1.46ms I²C），
 *   于是 t = now - s_ms_move0 变成 **无符号下溢**，得到 42 亿多，
 *   `t >= s_dur_ms` 立刻成立 → tau 被钳成 1 → **整段 S 曲线一拍跳到终点**。
 *   表现是"有时候 S 曲线陡得跟阶跃一样"，而且只在"这一拍刚好采了 MPU
 *   又刚好插补节拍到期”时出现，看着像随机。 */
static uint32_t s_now_ms;                   /* 本拍时间戳，proto_app_poll() 开头写一次 */

static uint8_t  s_moving;                   /* 1 = 正在插补 */
static uint8_t  s_profile;                  /* 本段速度曲线：PROTO_PROFILE_xxx（见 proto.h 四之一） */

/* ---- T3：上电自动回零 ----
 * 三个变量的关系和"谁先谁后"很容易搞混，写清楚：
 *   s_boot_home_pending = 1  还在等（上电时置 1；只有“人工接管”类的命令才清 0：
 *                            0x20 目标角、0x21 模式、0x22 急停、0x31 脉宽写入、
 *                            0x33 START。心跳/版本/只读查询**不清**，否则一次心跳
 *                            就能把上电回零悄悄取消）
 *   s_boot_home_active  = 1  正在回零（pending 转过来的，走完自己清 0）
 * 两者不会同时为 1，也不会同时为 0 之后再变回 1（一次性流程）。 */
static uint32_t s_ms_boot;                  /* 上电时刻（proto_app_init 里记） */
static uint8_t  s_boot_home_pending;        /* 1 = 还在等自动回零 */
static uint8_t  s_boot_home_active;         /* 1 = 自动回零已开始且仍拥有模式（人工接管要清） */

/* ---- T3：越界钳位 ----
 * 语义是"最近一条指令有没有越界"，**每条指令重算一次**，不是攒着的报警。
 * 清除途径有两条：下一条完全合法的指令到达 → 自动清 0；或发 0x21=3 强制清。
 * 越界了照样执行，只是执行的是**钳位后**的边界值（不冻结）。 */
static uint8_t  s_limit_hit;                /* 1 = 已钳位（→ status bit2） */

/* ---- 时间戳 ---- */
static uint32_t s_ms_target_rx;
static uint32_t s_ms_hb_rx;
static uint32_t s_ms_report;
static uint32_t s_ms_interp;                 /* 插补节拍（5ms = 200Hz），和上报分开算 */
static uint32_t s_ms_hb_tx;
static uint32_t s_ms_homing;

static uint8_t  s_hb_seq;
static uint8_t  s_started;

/* 调试模式标记：收到 0x31 置 1，收到 0x20 / 0x21 清 0。
 * 唯一的用途是 0x32 应答里那个"调试中"位，让上位机知道现在是不是在手动捅脉宽。 */
static uint8_t  s_dbg;

/* ==========================================================================
 * 统一四态读取（不是 T6 的完整迁移表，只是把现有状态收口到一个入口）
 *
 * 真值仍然只有下面三个已有变量：
 *   s_mode          手动 / 自动 / 回零
 *   s_fault         急停锁存
 *   s_sensor_fault  传感器丢失（可自恢复）
 *
 * 对外解释统一按 FAULT > HOMING > AUTO/MANUAL。这样答辩、状态位和以后新增的
 * 诊断接口不会各写一套判断。0x10 的 bit0/bit1 仍按协议描述“模式”，不直接
 * 等于这个四态枚举，所以 proto_app_status() 不重写那两位的现有语义。
 * ========================================================================== */
typedef enum
{
  APP_STATE_MANUAL = 0,
  APP_STATE_AUTO,
  APP_STATE_HOMING,
  APP_STATE_FAULT
} app_state_t;

static app_state_t app_get_state(void)
{
  if ((s_fault != 0u) || (s_sensor_fault != 0u))
  {
    return APP_STATE_FAULT;
  }
  if (s_mode == PROTO_MODE_HOMING)
  {
    return APP_STATE_HOMING;
  }
  if (s_mode == PROTO_MODE_AUTO)
  {
    return APP_STATE_AUTO;
  }
  return APP_STATE_MANUAL;
}

/* ==========================================================================
 * T4 传感器故障 → 安全态（**只在一进入的那一刻执行一次**）
 *
 * 三件事，顺序不能换：
 *   ① 置 s_sensor_fault —— 它同时是 bit2 的来源、move_start()/on_target()/
 *      on_pulse_set()/solve_cart() 的闸门
 *   ② s_moving = 0 —— 立刻停插补。放在关输出之前：插补还在跑的话，
 *      后面每一拍都会往 CCR 里写新值（虽然没输出），但一旦有人误开输出
 *      就会冲向一个几分钟前的旧目标
 *   ③ hold + （可选）关四路输出
 *
 * 为什么必须"只执行一次"：这个函数在设计上不幂等 —— 虽然重复调用没有副作用
 * （关两次输出还是关），但"进入故障"这个事件本身只能算一次，否则以后往里
 * 加带副作用的动作（比如记故障时间戳）就会出现重复计数。
 * ========================================================================== */
static void sensor_fault_enter(void)
{
  if (s_sensor_fault != 0u)
  {
    return;
  }

  s_sensor_fault = 1u;
  s_moving       = 0u;
  arm_joint_hold_position();       /* 底座闭环目标就地停住，避免恢复后冲向旧目标 */

#if (MPU6050_LOSS_CUT_OUTPUT != 0)
  {
    uint8_t j;

    /* T4 判据：1 秒内**停止输出**。四路一起关 —— 传感器失效时不知道哪一路
     * 的数据还能信，逐路判断等于给"错的关节继续动"留口子。
     * CCR 保留最后值，但 CCER 的通道使能位被清掉，PA0~PA3 不再输出脉冲。 */
    for (j = 0u; j < ARM_JOINT_NUM; j++)
    {
      arm_output_enable(j, 0u);
    }
  }
#endif
}

/* ------------------------------------------------------------------------- */
/* 小工具                                                                    */
/* ------------------------------------------------------------------------- */
static void put_i16(uint8_t *p, int16_t v)
{
  p[0] = (uint8_t)((uint16_t)v & 0xFFu);
  p[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFFu);
}

static void put_u16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static int16_t get_i16(const uint8_t *p)
{
  return (int16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

static uint16_t get_u16(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

/* float 度 → int16 的 0.1°（四舍五入，负号也要正确） */
static int16_t to_x10(float deg)
{
  return (int16_t)((deg >= 0.0f) ? (deg * 10.0f + 0.5f) : (deg * 10.0f - 0.5f));
}

/* ------------------------------------------------------------------------- */
/* J1 坐标换算：**没有了** —— 上位机和固件现在是同一个坐标系                  */
/* ------------------------------------------------------------------------- */

/* J1 的限位是 **home = 0、−145 ~ +145**（2026-12-04 实测硬限位 −148~+155，
 * 两端留余量后的真实可达范围）；AS5600 的接缝处理收在标定模块内。
 * 上位机和固件是**同一个坐标系**，没有换算层：
 *
 *     上位机 −145  ←→  固件 −145  ←→  负向一侧（硬限位 −148，留 3° 余量）
 *     上位机    0  ←→  固件    0  ←→  home
 *     上位机 +145  ←→  固件 +145  ←→  正向一侧（硬限位 +155，留 10° 余量）
 *   ArmHost 的滑块仍可拖到 ±180，超出 ±145 的部分由 store_q_x10() 钳位并置 bit2。
 *
 * 两边字节语义完全一致，所以 send_status() 直接把底座缓存值
 * （arm_joint_get_deg_cached()，5ms 刷新一次，不再现读 I²C）和
 * s_tgt_x10[0] 原样填进 0x10 帧，on_target() 也原样收，不做任何加减。
 * 线协议一个字节都没动，ArmHost 那边不用改。
 *
 * ⚠️ AS5600 原始角 → 机械角的换算已收进 base_read_deg() 的分段 LUT；
 *    协议层仍只收发机械角，改标定表不需要改 0x10/0x20 的字节语义。
 *
 * ⚠️ 只对 J1 有这套东西。J2/J3/J4 是位置型关节，0~180，不参与换算。 */

/* ------------------------------------------------------------------------- */
/* 状态位组装（正本 §4.2）                                                   */
/* ------------------------------------------------------------------------- */
static uint8_t status_bits(uint32_t now)
{
  const app_state_t state = app_get_state();
  uint8_t st = 0u;

  if (s_mode != PROTO_MODE_MANUAL)
  {
    st |= PROTO_ST_AUTO;                       /* bit0 自动 */
  }
  /* bit1 = 回零**进行中**。APP_HOMING_SHOW_MS 只是最短展示时间，不能当回零时长：
   * ARM_HOMING_MS 是 800ms，只按 500ms 判会在最后 300ms 提前灭灯，上位机若按
   * bit1 下降沿判“回零完成”，就会取到中间位。 */
  if ((s_mode == PROTO_MODE_HOMING) &&
      (((now - s_ms_homing) < APP_HOMING_SHOW_MS) ||
       (s_moving != 0u) || (arm_joint_moving() != 0u)))
  {
    st |= PROTO_ST_HOMING;                     /* bit1 正在回零 */
  }
  if (state == APP_STATE_FAULT)
  {
    st |= PROTO_ST_FAULT;                      /* bit2 故障态（急停 / 传感器丢失） */
  }
  /* bit3：插补没走完，**或者**底座闭环还没收敛。
   * 这两件事必须分开判 —— 插补走完（s_moving 清零）不代表真到位，
   * 底座是闭环追出来的，还要一点时间收尾。 */
  if ((s_moving != 0u) || (arm_joint_moving() != 0u))
  {
    st |= PROTO_ST_MOVING;
  }
  if ((s_i2c_fail != 0u) || (arm_joint_base_fault() != 0u))
  {
    st |= PROTO_ST_I2C_FAIL;                   /* bit4 I²C 失效（含底座编码器） */
  }
  if ((s_to_target != 0u) || (s_to_hb != 0u))
  {
    st |= PROTO_ST_TIMEOUT;                    /* bit5 指令超时 */
  }
  if (s_limit_hit != 0u)
  {
    /* 越界复用 bit2 故障位（依据见 proto.h 里 PROTO_ST_RESERVED 上方的说明）。
     * 注意这里**只置位，不冻结** —— s_fault 仍是 0，move_start() 不会被挡，
     * 手臂照钳位后的边界值正常走完。 */
    st |= PROTO_ST_FAULT;                      /* bit2 故障态（含越界） */
  }

  return (uint8_t)(st & (uint8_t)~PROTO_ST_RESERVED);   /* bit6~7 必须为 0 */
}

/* 对外只读包装：没有本拍快照时退回当前 tick。
 * 状态帧的实际发送走 status_bits(s_now_ms)，不再二次取钟。 */
uint8_t proto_app_status(void)
{
  return status_bits(HAL_GetTick());
}

/* ------------------------------------------------------------------------- */
/* 发送 0x10 状态帧                                                          */
/* ------------------------------------------------------------------------- */
static void send_status(void)
{
  uint8_t pl[PROTO_LEN_STATUS];
  uint8_t j;

  /* ★ 底座取**缓存值**，不在 50Hz 上报里现读 I²C：每条 0x10 现读会阻塞一次
   * I²C（超时 2ms），正好卡在 5ms 插补节拍里。
   * 缓存由 5ms 的 vel_tick() 每次读成功后刷新，最多旧一个插补拍。
   * J1 与上位机同坐标系（home = 0、−145~+145），原样上报。 */
  put_i16(&pl[0], to_x10(arm_joint_get_deg_cached()));
  for (j = 1u; j < ARM_JOINT_NUM; j++)
  {
    put_i16(&pl[(uint16_t)j * 2u], to_x10(arm_joint_get_deg(j)));
  }
  for (j = 0u; j < ARM_JOINT_NUM; j++)
  {
    put_i16(&pl[8u + (uint16_t)j * 2u], s_tgt_x10[j]);
  }

  /* 正本 §4.2：pitch 是"末端实测俯仰角"，无传感器时填 0。
   * T4：MPU6050 装在末端/小臂上，这里填加速度算出的**绝对倾角**（0.1°）。
   * 注意判 healthy：传感器丢了就填 0，不要拿最后一次缓存值硬撑 ——
   * 否则上位机会以为姿态还在，而实际上那已经是几百毫秒前的旧值了。 */
  put_i16(&pl[16], (mpu6050_healthy() != 0u) ? to_x10(mpu6050_pitch_deg()) : 0);
  pl[18] = status_bits(s_now_ms);

  (void)link_send_frame(PROTO_T_STATUS, pl, PROTO_LEN_STATUS);
}

/* ------------------------------------------------------------------------- */
/* 插补器（T2）：把"从 A 跳到 B"拆成每 5ms 一小步（200Hz）                            */
/* ------------------------------------------------------------------------- */

/* ==========================================================================
 * ★★★ 速度曲线：整个 T2 最该看懂的一块 ★★★
 *
 * 【要解决的问题】
 *   把一段角度变化（A → B）压在 dur_ms 毫秒里走完，问题只有一个：
 *   **这 dur_ms 里，时间怎么分配？**
 *   插补器每 5ms 都要回答：现在走到全程的百分之几了？这个百分数叫 s。
 *       q(t) = A + (B − A) × s(t)
 *   所以"算法"的全部内容就是 **s(t) 长什么样**，其余都是搬运。
 *
 * 【三种曲线 = s(t) 的三种形状】
 *   ① 阶跃 STEP（profile 0）
 *        s 从 0 直接跳到 1，舵机瞬间全速冲。
 *        不在这里实现 —— move_start() 里直接写到位，压根不进插补。
 *
 *   ② 梯形 TRAP（profile 1）
 *        速度先**匀加速**、再**匀速**、最后**匀减速**。
 *        速度曲线是个梯形 ⟹ s(t) 是「抛物线 + 直线 + 抛物线」。
 *        ★ 注意：**速度**是梯形，**位置**是 S 形，别搞反。
 *
 *   ③ S 曲线 SCURVE（profile 2）
 *        连加速度都做成连续的（jerk 有限），起停完全没有"顿"。
 *        位置曲线比梯形更顺，代价是同样时长里峰值速度更高。
 *
 * 【为什么用归一化时间 tau = t / dur，而不是直接算毫秒】
 *   这样 s(tau) 只跟**比例**有关，和这段走多久完全解耦。
 *   同一个函数，走 200ms 和走 2000ms 只是 t 和 dur 变了，形状一模一样 ——
 *   这正是"duration 只改快慢、不改终点"的数学原因。
 *
 * 【两个函数都必须满足的硬约束（不满足就是 bug）】
 *   s(0) = 0    起点必须是 0
 *   s(1) = 1    终点必须是 1，否则四轴对不齐、而且 s_moving 清不掉
 *   s 单调不减  否则中途会往回走
 * ========================================================================== */

/**
  * @brief  进度函数：把"时间进度"映射成"路程进度"
  * @param  profile PROTO_PROFILE_xxx（见 proto.h 四之一）
  * @param  tau     归一化时间 t/dur，调用方保证已经在 [0,1] 内
  * @retval 全程进度 s ∈ [0,1]
  */
static float profile_s(uint8_t profile, float tau)
{
  /* 两端先夹死：浮点误差可能让 tau 变成 1.0000001，那样 s 就 >1 了 */
  if (tau <= 0.0f)
  {
    return 0.0f;
  }
  if (tau >= 1.0f)
  {
    return 1.0f;
  }

  switch (profile)
  {
    case PROTO_PROFILE_SCURVE:
    {
      /* 五次多项式 smootherstep：s = 6τ⁵ − 15τ⁴ + 10τ³
       *
       * 为什么偏偏是这组系数：它是满足下面四个边界条件的**最低次多项式** ——
       *     s(0)=0、s(1)=1、s'(0)=s'(1)=0、s''(0)=s''(1)=0
       * 也就是说"起点和终点的速度为零、加速度也为零"，
       * 所以起停时既不会顿（速度连续），也不会"抽"（加速度连续）。
       *
       * 它的二阶导正是 120τ³ − 180τ² + 60τ，在 τ=0 和 τ=1 处都恰为 0。
       *
       * 代价：峰值速度 = 1.875 × 平均速度（出现在 τ=0.5），
       * 比梯形的 1.25 倍高不少 —— 同样时长里中间那段会明显更快。 */
      return (tau * tau * tau) * (10.0f + (tau * (-15.0f + (6.0f * tau))));
    }

    case PROTO_PROFILE_TRAP:
    {
      /* 梯形速度曲线：把归一化时间切成三段
       *     [0, r]        匀加速
       *     [r, 1−r]      匀速
       *     [1−r, 1]      匀减速
       *
       * 推导（r 就是 ARM_TRAP_ACC_RATIO）：
       *   设匀速段速度 Vp。加速段和减速段各是三角形，面积都为 Vp·r/2；
       *   匀速段面积 Vp·(1−2r)。
       *   总面积 = 1（走完全程）⟹ Vp·r + Vp·(1−2r) = Vp·(1−r) = 1
       *   ⟹ ★ Vp = 1/(1−r) > 1
       *
       *   ★★ 这就是梯形最反直觉的一点：为了"补回"加减速段少走的距离，
       *      匀速段的峰值速度**必须比平均速度高**（r=0.2 时高 25%）。
       *      所以"梯形比线性慢"是错的 —— 同样时长下梯形中间更快。
       *
       * 加速段：s = ∫₀^τ Vp·(u/r) du = Vp·τ²/(2r)
       * 匀速段：s = Vp·r/2 + Vp·(τ−r) = Vp·(τ − r/2)
       * 减速段：关于 τ=0.5 对称，直接用 1 − s(1−τ) 算，
       *         最省事也最不容易写错（手推三段容易在系数上翻车） */
      const float r = ARM_TRAP_ACC_RATIO;
      const float k = 2.0f * r * (1.0f - r);   /* 加速/减速段的分母，提出来免得算两遍 */

      if (tau < r)
      {
        return (tau * tau) / k;
      }
      if (tau > (1.0f - r))
      {
        const float u = 1.0f - tau;
        return 1.0f - ((u * u) / k);
      }
      return (tau - (0.5f * r)) / (1.0f - r);
    }

    case PROTO_PROFILE_STEP:
    default:
      /* 阶跃正常走不到这里（move_start 里已经直接写到位了）。
       * 真走到了说明有人传了未知 profile —— 按"直接到"处理，
       * 至少手臂还在动，不会一帧就不理了。 */
      return 1.0f;
  }
}

/**
  * @brief  进度对时间的导数 ds/dtau
  * @note   为什么要单独算它：底座是**闭环**关节，只靠 P 追一个移动的目标，
  *         永远会落后一截（稳态滞后 ≈ 速度 / Kp）。把"这一拍理论上该多快"
  *         前馈进去，误差才真能收敛到 0。
  *
  *         单位换算：v[度/秒] = dq[度] × (ds/dτ) × 1000 / dur[ms]
  *         因为 dτ/dt = 1/dur，而 dur 的单位是毫秒。
  *
  * @note   位置型关节用不到这个值（arm_joint_set_traj 会直接扔掉），
  *         但算出来的开销可以忽略，留着以后接 360° 底座闭环不欠账。
  */
static float profile_ds(uint8_t profile, float tau)
{
  if ((tau <= 0.0f) || (tau >= 1.0f))
  {
    return 0.0f;                 /* 两端速度为 0，这是三种曲线共同的性质 */
  }

  switch (profile)
  {
    case PROTO_PROFILE_SCURVE:
      /* s' = 30τ²(1−τ)²，在 τ=0.5 处取峰值 30×0.25×0.25 = 1.875 */
      return 30.0f * tau * tau * (1.0f - tau) * (1.0f - tau);

    case PROTO_PROFILE_TRAP:
    {
      const float r = ARM_TRAP_ACC_RATIO;
      const float k = r * (1.0f - r);

      if (tau < r)
      {
        return tau / k;                        /* 匀加速：速度线性上升 */
      }
      if (tau > (1.0f - r))
      {
        return (1.0f - tau) / k;               /* 匀减速：速度线性下降 */
      }
      return 1.0f / (1.0f - r);                /* 匀速：常数，就是上面的 Vp */
    }

    case PROTO_PROFILE_STEP:
    default:
      return 0.0f;
  }
}

/**
  * @brief  开始一段运动
  * @param  dur_ms  这段要走多少毫秒；0 = 立刻到位（等价于没有插补器的老行为）
  * @param  profile 速度曲线 PROTO_PROFILE_xxx；回零内部走梯形
  *
  * @note   起点取的是**此刻的实际位置**，不是上一个目标。
  *         上一段还没走完就来了新目标时，用"当前位置"当起点才能连续、不跳变。
  *         这就是打断续接：90°→45° 走到 70° 时改成 120°，就从 70° 继续往 120° 走，
  *         而不是先跳回 45° 再走（那样机械上会"抽"一下）。
  */
static void move_start(uint16_t dur_ms, uint8_t profile)
{
  uint8_t j;

  if ((s_fault != 0u) || (s_sensor_fault != 0u))
  {
    return;                          /* 故障态：不接受新动作（见文件头取舍 2）*/
  }

  for (j = 0u; j < ARM_JOINT_NUM; j++)
  {
    s_q_from[j] = arm_joint_get_deg(j);   /* 起点 = 当前实际角度 */
    arm_joint_set_manual(j, 0u);          /* 退出 0x31 手动模式，闭环接管 */
    arm_output_enable(j, 1u);             /* 标定时可能关过某一路，这里恢复 */
  }

  /* 未知档位降级成梯形，不报错。
   * 协议没要求设备对未知 profile 回错，而"降级"比"报错"稳：
   * 至少手臂还在按规矩走，不是一帧丢过去就当没收到。 */
  if (profile > PROTO_PROFILE_MAX)
  {
    profile = PROTO_PROFILE_TRAP;
  }

  /* ---- 阶跃：不插补，一步写到位 ----
   * 两个来源都会进这里，别以为只有其一：
   *   ① profile = 0  任务书规定的"阶跃"，这是主路径
   *   ② duration = 0 协议"为 0 表示按最大速度"，工程上就是不插补
   * ★ ① 优先：即使 duration=2000，只要 profile=0 也是**立刻**到位。 */
  if ((profile == PROTO_PROFILE_STEP) || (dur_ms == 0u))
  {
    for (j = 0u; j < ARM_JOINT_NUM; j++)
    {
      arm_joint_set_deg(j, (float)s_tgt_x10[j] / 10.0f);
    }
    s_moving = 0u;
    return;
  }

  s_profile  = profile;
  s_dur_ms   = dur_ms;
  s_ms_move0 = s_now_ms;      /* ★ 用本拍的时间戳，不要现调 HAL_GetTick()（见变量注释） */
  s_moving   = 1u;
}

/**
  * @brief  插补一拍：算出四个关节各自该到哪，交给执行层
  *
  * @note   ★ 核心只有两步：
  *             tau = t / dur          现在走到全程的百分之几（**时间**进度）
  *             s   = profile_s(tau)   该走到全程的百分之几（**路程**进度）
  *         然后 q = 起点 + (终点 − 起点) × s，四个关节用**同一个 s**，
  *         所以必然**同时出发、同时到达** —— 这就是"多轴联动"。
  *
  * @note   为什么"同一个 s"就够：s 是**全程**进度，不是角度进度。
  *         每个关节各自位移不同，但都处在同一个比例处，自然同起同停。
  *
  * @note   节拍 5ms（200Hz），由 proto_app_poll() 用 ARM_INTERP_TICK_MS 控制。
  *         舵机 PWM 只有 50Hz，CCR 实际 20ms 才生效一次 —— 200Hz 的价值不在于
  *         让舵机走得更细，而在于**每拍算出来的角度增量本身是连续的**。
  */
static void interp_tick(uint32_t now)
{
  uint8_t  j;
  uint32_t t;
  float    tau;
  float    s;
  float    ds;

  if (s_moving == 0u)
  {
    return;                          /* 没在动，一拍都不算 */
  }

  t = now - s_ms_move0;

  /* 兜底：同一拍里刚 move_start 就走到这儿，t 本该是 0。
   * 上面对 s_now_ms 的修法已经让这种情况不会发生了，但无符号相减
   * 一旦下溢就是 42 亿，代价是把整段轨迹抹平 —— 所以这里再加一道。
   * 判 (int32_t) 而不是直接比大小：差值超过 2^31 才算"未来"。 */
  if ((int32_t)t < 0)
  {
    t = 0u;
  }

  /* 夹住：不夹的话 tau 会大于 1，角度冲过头，而且 s_moving 永远清不掉 */
  if (t >= (uint32_t)s_dur_ms)
  {
    t        = (uint32_t)s_dur_ms;
    s_moving = 0u;
  }

  /* 两个 float 强转都不能省：整数除法 400/800 会得 0，
   * 现象是"舵机纹丝不动，到时间突然跳到终点" */
  tau = (float)t / (float)s_dur_ms;

  /* ★★★ 全部算法就在这两行 ★★★ */
  s  = profile_s(s_profile, tau);
  ds = profile_ds(s_profile, tau);

  for (j = 0u; j < ARM_JOINT_NUM; j++)
  {
    const float q_to = (float)s_tgt_x10[j] / 10.0f;
    const float dq   = q_to - s_q_from[j];       /* 本段总位移，带符号 */
    const float q    = s_q_from[j] + (dq * s);
    float       v    = 0.0f;

    if (s_moving != 0u)
    {
      /* 前馈速度 = 位移 × (ds/dτ) × 1000 / dur[ms]
       * 只有速度型关节（360° 底座）用得到；位置型的 arm_joint_set_traj
       * 会把 v 直接扔掉，但算这一次是免费的，以后接闭环不欠账。 */
      v = dq * ds * 1000.0f / (float)s_dur_ms;
    }
    arm_joint_set_traj(j, q, v);
  }
}

/* ------------------------------------------------------------------------- */
/* 各消息处理                                                                */
/* ------------------------------------------------------------------------- */
/* ------------------------------------------------------------------------- */
/* 四个关节角（0.1°）→ 钳位 → 写进 s_tgt_x10[] → 记限位标志                  */
/* ------------------------------------------------------------------------- */
/* 为什么抽成函数：
 * `0x20`（关节空间入口）和 `0x34`（笛卡尔逆解入口）最后都要落到同一件事 ——
 * 把四个角度钳进软限位、写成唯一的目标真值并置标志。
 * **复制一份钳位代码是绝对不能做的**：两份一旦不一致，`0x34` 那条路
 * 就成了绕过限位的后门，而且是"看着能跑"的那种后门。
 *
 * 返回值 = 1 表示至少有一个轴被钳位（调用方要用它回 0x05）。 */
/* 只判不改的限位检查：给 0x34 用。
 * 为什么不用 store_q_x10 的返回值：那个函数是“边判边写”，等它返回 1 时
 * s_tgt_x10 / s_limit_hit 已经被改脏了，再想“拒绝执行”就得回滚。 */
static uint8_t q_any_out_of_limit(const int32_t q_in[ARM_JOINT_NUM])
{
  uint8_t j;

  for (j = 0u; j < ARM_JOINT_NUM; j++)
  {
    int32_t lo = (int32_t)g_arm_joint[j].deg_min * 10;
    int32_t hi = (int32_t)g_arm_joint[j].deg_max * 10;

    if ((q_in[j] < lo) || (q_in[j] > hi))
    {
      return 1u;
    }
  }

  return 0u;
}

static uint8_t store_q_x10(const int32_t q_in[ARM_JOINT_NUM])
{
  uint8_t j;
  uint8_t limited = 0u;
  int32_t q;
  int32_t lo;
  int32_t hi;

  /* T3 越界钳位：取值 → 对比该关节的 [deg_min, deg_max] → 夹住 → 记标志。
   *
   * 为什么设备端还要夹一遍：上位机本来有软限位（正本 §6「下发前限幅保护」），
   * 但那是**上位机**的义务。设备端是最后一道防线 —— 上位机配置错了、
   * 或者有人拿串口助手手拼一帧，都不该让舵机去撞机械限位。
   *
   * 注意这里是"钳位后照边界走"，不是"拒绝执行"：拒绝会让手臂完全不动，
   * 那和任务书要的"被钳位"是两回事。
   *
   * 用 int32_t 算：int16_t 的 deg_max 乘 10 在 180 以内不会溢出，
   * 但以后要是有人把 deg_max 改成 4000（0.1° 单位），int16_t 就会悄悄溢出。 */
  for (j = 0u; j < ARM_JOINT_NUM; j++)
  {
    /* J1 和上位机同坐标系（home = 0、−145~+145），原样收，只做钳位。
     * J2/J3/J4 本来就是 0~180，也一样。 */
    q  = q_in[j];
    lo = (int32_t)g_arm_joint[j].deg_min * 10;
    hi = (int32_t)g_arm_joint[j].deg_max * 10;

    if (q < lo)
    {
      q       = lo;
      limited = 1u;
    }
    else if (q > hi)
    {
      q       = hi;
      limited = 1u;
    }

    s_tgt_x10[j] = (int16_t)q;
  }
  s_limit_hit = limited;   /* 每帧重算：下一条合法指令到达就自动清 0 */

  return limited;
}

/* ------------------------------------------------------------------------- */
/* 目标写进 s_tgt_x10[] 之后的公共收尾                                        */
/* ------------------------------------------------------------------------- */
/* `0x20` 和 `0x34` 都要做这六件事，顺序也有讲究：
 *   ① 退出回零态 ② 刷新"收到目标"时间戳 ③ 清超时标志 ④ 退出调试模式
 *   ⑤ 取消还没执行的上电自动回零 ⑥ 启动插补
 * 少做任何一条都会留下"以前能用、现在莫名其妙"的 bug，所以不许各写一份。 */
static void commit_target(uint16_t dur, uint8_t profile)
{
  if (s_mode == PROTO_MODE_HOMING)
  {
    s_mode = PROTO_MODE_AUTO;        /* 收到新的目标就退出回零 */
  }

  s_ms_target_rx = s_now_ms;
  s_to_target    = 0u;
  s_dbg          = 0u;               /* 回到正常控制流，退出调试模式 */

  /* 人已经在发目标了 → 取消还没执行的上电自动回零。
   * 不取消的话，可能出现"上位机正命令它去某处，500ms 到了却被拽回零位"。
   * 已经开始的自动回零也要交出所有权：否则 1.6 段会在新目标走完后
   * 把 AUTO 强行改回 MANUAL，bit0/bit5 的语义都会坏。 */
  s_boot_home_pending = 0u;
  s_boot_home_active  = 0u;

  /* 重复收到同一个目标也没关系：起点=当前位置、终点=目标，
   * 走过去是 0 位移，无害。 */
  move_start(dur, profile);
}

/* ------------------------------------------------------------------------- */
static void on_target(const proto_frame_t *fr)
{
  uint8_t  j;
  uint16_t dur;
  uint8_t  profile;
  int32_t  q_in[ARM_JOINT_NUM];

  if (fr->len != PROTO_LEN_TARGET)
  {
    return;                          /* 长度不对直接忽略，不当成致命错误 */
  }
  /* 故障态一律不改目标。0x20 没有应答，如果这里还写 s_tgt_x10、刷超时、
   * 清 s_dbg，0x10 会报出一个从未执行的 q_tgt，还会把 bit5 掩盖掉；
   * 退出故障的唯一入口是 0x21=3（附件一 §4.4）。 */
  if ((s_fault != 0u) || (s_sensor_fault != 0u))
  {
    return;
  }

  for (j = 0u; j < ARM_JOINT_NUM; j++)
  {
    q_in[j] = (int32_t)get_i16(&fr->payload[(uint16_t)j * 2u]);   /* 0.1° */
  }
  (void)store_q_x10(q_in);           /* 钳位 + 写 s_tgt_x10[] + 置 s_limit_hit */

  /* 0x20 载荷：q1~q4_tgt(8B) + duration u16(2B) + profile u8(1B) */
  dur     = get_u16(&fr->payload[8]);
  profile = fr->payload[10];

  /* profile 的三个取值见 proto.h「四之一」：0 阶跃 / 1 梯形 / 2 S 曲线。
   * 以前这里写的是 (void)profile，三档全按"线性匀速"跑 —— 那是不对的：
   * 任务书根本没定义"线性"这一档，评审一看速度曲线就露馅。
   * 合法性检查（未知值降级成梯形）放在 move_start() 里，这里只管透传。 */

  commit_target(dur, profile);
}

/* ------------------------------------------------------------------------- */
/* 0x34：笛卡尔目标 → 逆解成关节角                                            */
/* ------------------------------------------------------------------------- */
/* 链路：
 *
 *     x,y,z ──[kin_c2s]──> θ,d,α ──[kin_scs_solve]──> J1,J2,J3
 *
 * 三段各管各的，别混：
 *   kin_c2s   只管坐标换算，不判可达、不限幅
 *   kin_scs   只管几何，判"够不够得到"，**不限幅**（它自己文档写明"限幅是调用方的事"）
 *   solve_cart 判奇点、判可达、对齐坐标系；限幅和启动插补由调用方做
 *
 * 返回值见 proto.h 的 PROTO_CART_* 码；只有 OK / SING_BASE 时才填了 q_out。
 */
static uint8_t solve_cart(const proto_frame_t *fr, int32_t q_out[ARM_JOINT_NUM])
{
  uint8_t  j;
  uint8_t  st;
  float    cur_theta;
  float    theta = 0.0f;
  float    d_mm  = 0.0f;
  float    alpha = 0.0f;
  float    d_lo  = 0.0f;
  float    d_hi  = 0.0f;
  float    j1;
  float    tj[ARM_JOINT_NUM];
  kin_c2s_in_t  xyz;
  kin_scs_tgt_t tgt;
  kin_scs_out_t sol;

  /* ---- ① 三道闸：长度 / 故障 / 有没有标定 ---- */
  if (fr->len != PROTO_LEN_CART)
  {
    return PROTO_CART_BADLEN;
  }
  /* 与 move_start() 取同一判据：只有 s_fault 不够 —— 传感器故障时
   * move_start() 会直接 return，但这里若放行就会先 store + commit 再回 0x00
   * “已执行”，而手臂一下都没动（proto.h 约定 0x00 = 已经动了）。 */
  if ((s_fault != 0u) || (s_sensor_fault != 0u))
  {
    return PROTO_CART_FAULT;
  }
  if (kin_scs_ready() == 0u)
  {
    /* 几何参数（L1/L2）还是 0：解出来全是胡说，宁可拒绝也不动一下。 */
    return PROTO_CART_NOT_READY;
  }

  /* ---- ② 取当前底座角：只用于"目标落在底座转轴上"那个奇点 ---- */
  /* 底座读失败时 arm_joint_get_deg() 现在返回**上一次成功值**（不再有
   * −100/−200 哨兵），但它最多只旧 5ms；故障期间仍用协议层自己的目标角兜底，
   * 避免拿一个“可能已经过期”的实测值去算奇点分支。 */
  cur_theta = arm_joint_get_deg(0u);
  if (arm_joint_base_fault() != 0u)
  {
    cur_theta = (float)s_tgt_x10[0] * 0.1f;
  }

  /* 0x34 载荷：x,y,z int16(0.1mm) + duration u16(2B) + profile u8(1B) */
  xyz.x_mm = (float)get_i16(&fr->payload[0]) * 0.1f;
  xyz.y_mm = (float)get_i16(&fr->payload[2]) * 0.1f;
  xyz.z_mm = (float)get_i16(&fr->payload[4]) * 0.1f;

  /* ---- ③ 坐标变换（内含奇点一：目标在底座转轴上）---- */
  st = kin_c2s_deg(&xyz, cur_theta, &theta, &d_mm, &alpha);
  if (st == KIN_C2S_FAIL)
  {
    /* d≈0：目标点就落在肩轴心上，仰角 α 无定义。
     * 这不是"够不到"，是"这个问题本身没有答案" —— 末端不可能待在肩轴心上。
     * 拒绝，**不要**硬编一个 α = 0 出来。 */
    return PROTO_CART_SING_AXIS;
  }

  /* ---- ④ 可达性判定：先判，才能把"够不到"和"解算内部失败"分开报 ---- */
  kin_scs_reach(&d_lo, &d_hi);
  if ((d_mm < d_lo) || (d_mm > d_hi))
  {
    return PROTO_CART_UNREACHABLE;
  }

  /* ---- ⑤ 球坐标 → 关节角 ---- */
  tgt.theta_deg = theta;
  tgt.d_mm      = d_mm;
  tgt.alpha_deg = alpha;
  if (kin_scs_solve(&tgt, &sol) == 0u)
  {
    return PROTO_CART_UNREACHABLE;   /* 兜底：预判放过了，但几何上仍然无解 */
  }

  /* ---- ⑥ ⚠️ 坐标系对齐：这一步漏了会算错，而且不报任何错 ---- */
  /* kin_scs_solve() 的 out->j1_deg 是 norm360(...)，范围 **0 ~ 360**；
   * 而 arm_cfg.c 里 J1 是 **−145 ~ +145**。不绕的后果：
   *     θ = 330°（其实就是 −30°）→ j1 = 330 → 被钳到 145° → 关节反着跑一大截。
   * 绕回的逻辑放在 kin_scs_wrap180()（左闭右开 [−180, 180)），那里能被单测钉死，
   * 这里不要就地再写一遍 while，两份一不一致就又是个"看着能跑"的 bug。 */
  j1 = kin_scs_wrap180(sol.j1_deg);

  tj[0] = j1;
  tj[1] = sol.j2_deg;
  tj[2] = sol.j3_deg;
  /* J4 夹爪不在逆解范围内（kin_scs 只出 J1/J2/J3，“跟 j4 没关系”）
   * → 保持**当前命令值**不动。用 s_tgt_x10[3]（目标）而不是实测角：
   * 位置型关节的实测角本来就是 CCR 反算，两者相等，但目标值不带噪声。 */
  tj[3] = (float)s_tgt_x10[3] * 0.1f;

  /* 浮点度 → 0.1°：直接调文件顶上的 to_x10()，别在这里再手写一遍四舍五入。
   * （它内部已经处理了负数 —— C 的强制转换是**向零截断**，−0.46° × 10 = −4.6
   *  会截成 −4 而正确应是 −5，直接 (int16_t)(x * 10) 在负角度附近会偏半个 LSB。） */
  for (j = 0u; j < ARM_JOINT_NUM; j++)
  {
    q_out[j] = (int32_t)to_x10(tj[j]);
  }

  return (st == KIN_C2S_SING_BASE) ? PROTO_CART_SING_BASE : PROTO_CART_OK;
}

/* ------------------------------------------------------------------------- */
static void on_cart(const proto_frame_t *fr)
{
  uint8_t pl[PROTO_LEN_CART_REPLY];
  uint8_t code;
  uint8_t limited;
  int32_t q_in[ARM_JOINT_NUM];

  code = solve_cart(fr, q_in);

  if ((code == PROTO_CART_OK) || (code == PROTO_CART_SING_BASE))
  {
    /* ★ 0x34 越限**拒绝**，不钳位。
     * 逆解出的关节角越限，说明这个末端目标本身就在关节空间外；静默钳位会
     * 让末端偏出几十度（实测可到 ~80°），却回 0x05/0x00 说“已执行”。
     * 0x20 保留钳位语义（T3 明确要“被钳位”），0x34 是 A1 的取点入口，宁可不动。
     * 注意这里只判不改：不能先 store 再发现越限，s_tgt_x10 已经脏了。 */
    limited = q_any_out_of_limit(q_in);
    if (limited != 0u)
    {
      code = PROTO_CART_LIMITED;     /* 没动，手臂保持原位 */
    }
    else
    {
      (void)store_q_x10(q_in);       /* 和 0x20 走同一道限位闸 */
      commit_target(get_u16(&fr->payload[6]), fr->payload[8]);
    }
  }

  pl[0] = code;
  (void)link_send_frame(PROTO_T_CART, pl, PROTO_LEN_CART_REPLY);
}

static void on_mode(const proto_frame_t *fr)
{
  uint8_t j;

  if (fr->len != PROTO_LEN_MODE)
  {
    return;
  }
  /* 故障态下只认 0x21=3：0/1/2 不能清故障。否则 0x21=2 会亮 bit1、
   * 把 s_tgt_x10 改成 home 却动不了，上位机看到“正在回零”却永远不动，
   * 与附件一 §4.4「仅允许 0x21 填 3 复位」直接冲突。 */
  if (((s_fault != 0u) || (s_sensor_fault != 0u)) &&
      (fr->payload[0] != PROTO_MODE_CLEAR_FAULT))
  {
    return;
  }

  switch (fr->payload[0])
  {
    case PROTO_MODE_MANUAL:
      s_mode = PROTO_MODE_MANUAL;
      /* 切模式那一刻重置“收到目标”计时：s_ms_target_rx 只在 commit_target()
       * 里刷新，手动待久一点再进 AUTO，bit5 会当帧就亮（不是 3 秒后）。 */
      s_ms_target_rx = s_now_ms;
      s_to_target    = 0u;
      break;

    case PROTO_MODE_AUTO:
      s_mode = PROTO_MODE_AUTO;
      s_ms_target_rx = s_now_ms;
      s_to_target    = 0u;
      break;

    case PROTO_MODE_HOMING:
      s_mode      = PROTO_MODE_HOMING;
      s_ms_homing = s_now_ms;
      s_ms_target_rx = s_now_ms;   /* 同 MANUAL/AUTO：回零不是“没收到目标” */
      s_to_target    = 0u;
      s_limit_hit    = 0u;              /* 回零不走 store_q_x10，越界位要在这里清，
                                         * 否则 bit2 会粘着上一次的越界 */
      for (j = 0u; j < ARM_JOINT_NUM; j++)
      {
        s_tgt_x10[j] = (int16_t)((int16_t)g_arm_joint[j].deg_home * 10);
      }
      /* 回零也走插补，别一步跳回去 —— 直接跳会"啪"一下，夹爪里夹着东西会掉。
       * 固定用**梯形**（不是阶跃、也不是 S）：回零是每次上电都要跑一遍的动作，
       * 梯形起停柔和、峰值速度也不高（1.25 倍），最不容易撞机械限位；
       * S 曲线的峰值速度是 1.875 倍，回零这种"贴着限位走"的动作不适合。 */
      move_start(ARM_HOMING_MS, PROTO_PROFILE_TRAP);
      break;

    case PROTO_MODE_CLEAR_FAULT:
      /* 正本 §4.5：急停后**唯一**的复位途径。
       * 复位后回到手动模式，需要再收 0x21=1 才进自动 —— 防止一解锁就自己动。
       * 若故障来自急停，四路 PWM 仍保持关闭；后续新目标/回零或 0x31 显式 EN
       * 才会重新开启输出，避免清除故障那一刻舵机突然上电。
       * （T4 传感器故障同样会关四路输出，恢复路径一样：等新指令。）
       *
       * T4 的传感器故障**不在这里清**：它由 mpu6050_tick() 按"能不能读到数"
       * 自动置位/清除（插回去就恢复），因为 I²C 掉线不是"急停"，不该要求
       * 人工解锁；但恢复后同样不会自己动，要等新的 0x20。 */
      s_fault = 0u;
      s_limit_hit = 0u;              /* 越界标志也一起清：它现在挂在 bit2 上，
                                      * 不清的话清完故障 bit2 还亮着，用户会以为没清掉 */
      s_mode  = PROTO_MODE_MANUAL;
      break;

    default:
      /* 未知模式值：真·忽略。
       * 不能只 break —— 那样会继续执行下面的公共收尾，把调试模式和待执行的
       * 上电回零一起清掉，等于“发个错值就把状态改了”。 */
      return;
  }

  /* 走到这里说明是**认识的**模式值。切模式 = 退出调试模式：
   * 收到模式帧意味着"要按正常流程控制"。 */
  s_dbg = 0u;

  /* 显式发过**认识**的模式帧 = 人接管了，取消上电自动回零
   * （尤其是 0x21=1 自动模式：上位机正要自己发目标，别被回零打断）。
   * active 也要清：已经开始的自动回零不能再在结束后把模式改回 MANUAL。 */
  s_boot_home_pending = 0u;
  s_boot_home_active  = 0u;
}

static void on_estop(const proto_frame_t *fr)
{
  uint8_t j;

  if ((fr->len == PROTO_LEN_ESTOP) && (fr->payload[0] == PROTO_ESTOP_ON))
  {
    s_fault  = 1u;                   /* 故障锁存 + bit2 */
    s_moving = 0u;                   /* 立刻停插补：再晚一拍就又多走一步 */
    arm_joint_hold_position();       /* 底座闭环目标就地停住，避免解除后冲向旧目标 */

    /* 协议 §4.5：立即停止输出。四路全部关闭，SG90 随即失去保持力矩，
     * 这是用户 2026-11-29 明确确认的急停语义。CCR 保留最后值，但不再输出脉冲。 */
    for (j = 0u; j < ARM_JOINT_NUM; j++)
    {
      arm_output_enable(j, 0u);
    }

    /* 急停了就别再自动回零 —— 故障态下 move_start() 本来也会拒绝，
     * 但把 pending 清掉更干净：否则故障解除后会突然冒出来走一段。 */
    s_boot_home_pending = 0u;
    s_boot_home_active  = 0u;
  }
}

static void on_heartbeat(const proto_frame_t *fr)
{
  if (fr->len != PROTO_LEN_HEARTBEAT)
  {
    return;
  }

  s_ms_hb_rx = s_now_ms;
  s_to_hb    = 0u;

  /* 正本 §4.6：**原样回发**，不是回自己的计数器 */
  (void)link_send_frame(PROTO_T_HEARTBEAT, &fr->payload[0], PROTO_LEN_HEARTBEAT);
}

static void on_version(const proto_frame_t *fr)
{
  uint8_t pl[PROTO_LEN_VERSION];

  (void)fr;                          /* 查询载荷是固定 01 00，不用看 */

  /* 正本 §4.7：设备侧**固定**填 0x01、0x00 —— 这是协议版本，不是固件版本 */
  pl[0] = PROTO_VER_MAJOR;
  pl[1] = PROTO_VER_MINOR;
  (void)link_send_frame(PROTO_T_VERSION, pl, PROTO_LEN_VERSION);
}

/* ------------------------------------------------------------------------- */
/* 0x31 单路脉宽设定（调试 / 标定用）                                        */
/* ------------------------------------------------------------------------- */
static void on_pulse_set(const proto_frame_t *fr)
{
  uint8_t  servo;
  uint16_t us;
  uint8_t  flags;

  if (fr->len != PROTO_LEN_PULSE_SET)
  {
    return;                          /* 长度不对：静默忽略，不当致命错误 */
  }

  servo = fr->payload[0];
  if (servo >= (uint8_t)ARM_JOINT_NUM)
  {
    return;                          /* 关节号越界：忽略 */
  }

  /* 小端：低字节在前 */
  us    = (uint16_t)((uint16_t)fr->payload[1] | ((uint16_t)fr->payload[2] << 8));
  flags = fr->payload[3];

  /* ① 故障态下**拒绝**调试写入。
   * 这是安全边界：急停的语义是"谁都别再动"。如果 0x31 能绕过去，
   * 急停就成了摆设 —— 一个上位机 bug 就能把手臂一路捅到极限。
   * 传感器故障同样拒绝：T4 要求"传感器失效 → 1 秒内停止输出"，
   * 如果 0x31 还能写脉宽，这条安全要求就绕过去了。
   * 要恢复先发 0x21 = 3 清故障（传感器故障则等它自己恢复）。 */
  if ((s_fault != 0u) || (s_sensor_fault != 0u))
  {
    return;
  }

  /* ①.5 这是人工接管：取消尚未执行的上电自动回零。
   * 不清的话，上电 500ms 后的自动回零会把刚标定/写入的脉宽顶掉
   * （plan.md 里写明“收到 0x20/0x21/0x22/0x31 任意一帧即取消”，
   *  之前的实现漏了 0x31 这一条）。放在长度/关节号/故障都通过之后：
   * 一帧畸形或越界的 0x31 不该产生任何副作用。 */
  s_boot_home_pending = 0u;

  /* ② 这里**不夹**脉宽：arm_set_us() 自己会夹到 [500, 2500]。
   * 同一个数夹两遍没有意义，只会让人以为存在两层不同的限制。
   * 协议层只负责解帧和查长度，范围由 arm_pwm 那一层统一把关。 */

  /* ③ 先写脉宽，再决定开不开输出，顺序不能反。
   * 反过来的话，通道会按寄存器里的旧值先输出一小段，舵机"抖一下" ——
   * 标定时这一下很容易被人误判成"已经到限位了"。 */
  /* 越界标志：arm_set_us() 内部会夹到 [500, 2500]，但那之后我们就不知道
   * "原来是多少"了 —— 所以必须**先判再写**。
   * ArmHost README §12.3 对 0x31 就是这么要求的：「越界时按 500/2500µs 钳位并置 status」。
   * 和 0x20 一样，每条指令重算一次，发一条合法脉宽就自动清掉。 */
  s_limit_hit = (uint8_t)(((us < SERVO_US_NOMINAL_MIN) ||
                           (us > SERVO_US_NOMINAL_MAX)) ? 1u : 0u);

  arm_set_us(servo, us);
  arm_output_enable(servo, (uint8_t)(((flags & PROTO_PULSE_FLAG_EN) != 0u) ? 1u : 0u));

  /* ④ **停插补**。不写这一句的话，下一个 20ms 的 interp_tick() 会把刚写的
   * 脉宽又覆盖回去 —— 标定时表现为"按一次动一下，然后自己跑回原来的目标"，
   * 而且你会以为是舵机的问题，查半天。 */
  s_moving = 0u;

  /* ⑤ 这一路交给手动，闭环别抢（只有底座是闭环关节时才有意义） */
  arm_joint_set_manual(servo, 1u);

  /* ⑥ flags bit1「其余舵机保持」：把**闭环关节**的目标改成它当前位置。
   * 位置型关节不用处理 —— CCR 不被改写，它自己就保持住了。
   * 只停插补是不够的：底座的闭环会继续朝老目标跑，那就不是"保持"了。 */
  arm_joint_hold_position();

  /* ⑦ 同步目标角，避免 0x10 帧里出现 "act 变了、tgt 还是老值" 的假象。
   * 注意这里走 arm_joint_get_deg()：位置型会把角度夹在该关节 [deg_min, deg_max] 内，
   * 所以标定扫到范围外时，tgt 只是"夹取后的等价角度"，判断行程别看它，看 0x32。 */
  s_tgt_x10[servo] = to_x10(arm_joint_get_deg(servo));

  s_dbg = 1u;
}

/* ------------------------------------------------------------------------- */
/* 0x32 脉宽回读（查询 → 应答）                                              */
/* ------------------------------------------------------------------------- */
static void on_pulse_get(const proto_frame_t *fr)
{
  uint8_t pl[PROTO_LEN_PULSE_REPLY];
  uint8_t st = 0u;
  uint8_t j;

  if (fr->len != PROTO_LEN_PULSE_QUERY)
  {
    return;                          /* 查询帧长度必须是 1 */
  }

  /* 四路当前脉宽：直接读 CCR 换算，读的是芯片里的真实值，不是软件缓存 */
  for (j = 0u; j < ARM_JOINT_NUM; j++)
  {
    put_u16(&pl[(uint16_t)j * 2u], arm_get_us(j));
  }

  if (s_dbg != 0u)   { st |= PROTO_DBG_ACTIVE; }
  if ((s_fault != 0u) || (s_sensor_fault != 0u)) { st |= PROTO_DBG_FAULT; }

  pl[8] = st;

  (void)link_send_frame(PROTO_T_PULSE_GET, pl, PROTO_LEN_PULSE_REPLY);
}

/* ------------------------------------------------------------------------- */
/* 0x30 传感器原始数据（查询 → 应答）                                         */
/* ------------------------------------------------------------------------- */
static void on_sensor_raw(const proto_frame_t *fr)
{
  uint8_t          pl[PROTO_LEN_SENSOR_REPLY];
  mpu6050_sample_t s;
  uint8_t          st = 0u;
  uint8_t          valid;

  if (fr->len != PROTO_LEN_SENSOR_QUERY)
  {
    return;                          /* 查询帧长度必须是 1 */
  }

  /* 没数据时 s 是全 0（驱动里 memset 过），回 0 比回垃圾值诚实。
   * bit0 用这次读取的返回值，不用 healthy() —— 刚唤醒的 50ms 里
   * healthy() 已经是 1，但还没有有效样本。 */
  valid = mpu6050_get_sample(&s);

  /* 载荷：6×int16 原始计数 + temp + pitch(0.1°) + status */
  put_i16(&pl[0],  s.ax);
  put_i16(&pl[2],  s.ay);
  put_i16(&pl[4],  s.az);
  put_i16(&pl[6],  s.gx);
  put_i16(&pl[8],  s.gy);
  put_i16(&pl[10], s.gz);
  put_i16(&pl[12], s.temp);
  put_i16(&pl[14], to_x10(s.pitch_deg));

  if (valid != 0u)                                 { st |= PROTO_SENSOR_ST_OK; }
  if (mpu6050_calib_state() == MPU6050_CAL_RUNNING){ st |= PROTO_SENSOR_ST_CALIB; }
  if (mpu6050_faulted() != 0u)                    { st |= PROTO_SENSOR_ST_FAULT; }
  if (mpu6050_calib_state() == MPU6050_CAL_DONE)  { st |= PROTO_SENSOR_ST_CALIBRATED; }
  pl[16] = st;

  (void)link_send_frame(PROTO_T_SENSOR_RAW, pl, PROTO_LEN_SENSOR_REPLY);
}

/* ------------------------------------------------------------------------- */
/* 0x33 陀螺零偏标定（命令 → 应答）                                           */
/* ------------------------------------------------------------------------- */
static void on_gyro_calib(const proto_frame_t *fr)
{
  uint8_t pl[PROTO_LEN_CALIB_REPLY];
  uint8_t state;
  uint8_t reason;
  uint8_t cmd;
  float   bx = 0.0f;
  float   by = 0.0f;
  float   bz = 0.0f;

  if (fr->len != PROTO_LEN_CALIB_CMD)
  {
    return;
  }

  cmd    = fr->payload[0];
  state  = mpu6050_calib_state();
  reason = mpu6050_calib_reason();

  if (cmd == PROTO_CALIB_START)
  {
    /* 两个前置条件：
     *   ① 传感器在线 —— 不在线时采不到数，直接回 NO_SENSOR；
     *   ② 机械臂静止 —— 动着采 5 秒，采到的是"运动 + 零偏"，标了比不标更糟。 */
    if (mpu6050_healthy() == 0u)
    {
      state  = PROTO_CALIB_ERROR;
      reason = PROTO_CALIB_R_NO_SENSOR;
    }
    else if ((s_moving != 0u) || (arm_joint_moving() != 0u))
    {
      state  = PROTO_CALIB_ERROR;
      reason = PROTO_CALIB_R_MOVING;
    }
    else if (mpu6050_calib_start() != 0u)
    {
      /* 标定也是人工接管：5 秒静止采样期间绝不能让上电回零把机械臂带走。
       * 放在 start 成功之后 —— 被 NO_SENSOR / MOVING 拒绝时不该改任何状态。 */
      s_boot_home_pending = 0u;
      state  = PROTO_CALIB_RUNNING;
      reason = PROTO_CALIB_R_OK;
    }
    else
    {
      state  = PROTO_CALIB_ERROR;
      reason = mpu6050_calib_reason();
    }
  }
  else if (cmd == PROTO_CALIB_ABORT)
  {
    mpu6050_calib_abort();
    state  = mpu6050_calib_state();
    reason = mpu6050_calib_reason();
  }
  else
  {
    /* PROTO_CALIB_QUERY 及未知值：只报状态，不改任何东西 */
  }

  mpu6050_calib_get_bias(&bx, &by, &bz);

  pl[0] = state;
  pl[1] = mpu6050_calib_progress();
  pl[2] = reason;
  put_i16(&pl[3], (int16_t)(bx * 10.0f));   /* 0.1°/s */
  put_i16(&pl[5], (int16_t)(by * 10.0f));
  put_i16(&pl[7], (int16_t)(bz * 10.0f));

  (void)link_send_frame(PROTO_T_GYRO_CALIB, pl, PROTO_LEN_CALIB_REPLY);
}

/* ------------------------------------------------------------------------- */
static void dispatch(const proto_frame_t *fr)
{
  switch (fr->type)
  {
    case PROTO_T_TARGET:    on_target(fr);    break;
    case PROTO_T_MODE:      on_mode(fr);      break;
    case PROTO_T_ESTOP:     on_estop(fr);     break;
    case PROTO_T_HEARTBEAT: on_heartbeat(fr); break;
    case PROTO_T_VERSION:   on_version(fr);   break;
    case PROTO_T_PULSE_SET: on_pulse_set(fr); break;
    case PROTO_T_PULSE_GET: on_pulse_get(fr); break;
    case PROTO_T_SENSOR_RAW: on_sensor_raw(fr); break;
    case PROTO_T_GYRO_CALIB: on_gyro_calib(fr); break;
    case PROTO_T_CART:       on_cart(fr);       break;   /* A1: 笛卡尔逆解 */

    default:
      /* 未知类型：静默丢弃。正本要求"不回复"，也绝不能崩。 */
      break;
  }
}

/* ------------------------------------------------------------------------- */
/* 对外                                                                      */
/* ------------------------------------------------------------------------- */
void proto_app_init(void)
{
  const uint32_t now = HAL_GetTick();
  uint8_t j;

  link_init();

  for (j = 0u; j < ARM_JOINT_NUM; j++)
  {
    s_tgt_x10[j] = (int16_t)((int16_t)g_arm_joint[j].deg_home * 10);
    s_q_from[j]  = (float)g_arm_joint[j].deg_home;   /* 上电即静止：起点=终点=零位 */
  }

  /* 插补器上电就是"停着的"，否则第一拍会莫名其妙走一段 */
  s_dur_ms   = 0u;
  s_ms_move0 = now;
  s_now_ms   = now;
  s_moving   = 0u;
  s_profile  = PROTO_PROFILE_TRAP;    /* 默认档位；0x20 来了会按载荷里的 profile 覆盖 */

  s_mode       = PROTO_MODE_MANUAL;   /* 上电先进手动，等上位机发 0x21=1 才自动化 */
  s_fault      = 0u;
  s_sensor_fault = 0u;
  s_i2c_fail   = 0u;
  s_to_target  = 0u;
  s_to_hb      = 0u;
  s_hb_seq     = 0u;
  s_started    = 1u;
  s_dbg        = 0u;

  /* T3：登记"等会儿要自动回零"。这里**只登记不动手** ——
   * 真正动起来在 proto_app_poll 里，因为要等 500ms 让舵机先从中位稳住。
   * 为什么不在 init 里直接 move_start：init 时 MX_TIM2 刚起、舵机可能正在上电
   * 抽动，这时候又给它一个新目标，会出现"两只手同时拽"的抖动。 */
  s_ms_boot           = now;
  s_boot_home_pending = 1u;
  s_boot_home_active  = 0u;

  s_limit_hit         = 0u;           /* T3：上电没有越界 */

  /* 超时计时从现在开始算，避免上电瞬间就报超时 */
  s_ms_target_rx = now;
  s_ms_hb_rx     = now;
  s_ms_report    = now;
  s_ms_interp    = now;                /* 插补节拍单独计时（5ms），和上报分开 */
  s_ms_hb_tx     = now;
  s_ms_homing    = (uint32_t)(now - APP_HOMING_SHOW_MS);   /* 不在回零中 */
}

void proto_app_poll(void)
{
  proto_frame_t fr;
  uint32_t      now;

  if (s_started == 0u)
  {
    return;
  }

  now = HAL_GetTick();
  s_now_ms = now;                      /* ★ 本拍唯一的时间戳，move_start() 也用这个 */

  /* 0) T4 传感器：50Hz 采样 + 失联判定。
   *    必须放在收帧之前：这一拍已经判故障的话，刚收到的 0x20 不能再让手臂动。
   *
   *    故障动作 = 停插补 + 底座原地保持 + **关闭四路 PWM 输出**（见 sensor_fault_enter()）。
   *    为什么关输出：T4 判据是"1 秒内停止输出"，只冻住目标、脉宽照发不算停。
   *    代价是 J2/J3/J4 失去保持力矩会下垂（J1 竖直底座只会停转）—— 这是任务书
   *    要的安全态，与急停同一取舍，详情见文件头取舍 6 / MPU6050_LOSS_CUT_OUTPUT。
   *
   *    恢复：传感器重新读到数就自动清 s_sensor_fault / bit2 / bit4，
   *    但**不会自动重新使能输出、也不会自动继续跑** —— 必须等上位机重新发
   *    0x20（或 0x21=2 / 0x31 EN），由 move_start() 里的 arm_output_enable(j,1) 打开。
   *    这样拔插一次不会让手臂突然朝一个几分钟前的旧目标冲过去。 */
  mpu6050_tick(now);
  {
    const uint8_t f = mpu6050_faulted();

    /* 状态位 bit4 **永远如实上报**，不管传感器是不是必需件。
     * 上位机该看到的告警一条都不能少。 */
    s_i2c_fail = f;

#if (MPU6050_REQUIRED != 0)

    /* ===== 严格模式（T4 正式验收用）=====
     * 传感器是必需件：丢线就锁臂。
     * 理由：倾角就是 T4 的判据，读不到等于测不了，继续动没有意义。 */
    if (f != 0u)
    {
      sensor_fault_enter();          /* 停插补 + hold + 关四路输出（见函数注释） */
    }
    else
    {
      s_sensor_fault = 0u;           /* 只清故障位；输出仍关，等新指令重新使能 */
    }

#else

    /* ===== MPU6050_REQUIRED == 0：可选件，丢线宽容 =====
     * 2026-12-02 学长同意演示期采用该策略：MPU 只报 pitch / 做故障检测，不参与运动学；
     * 线松时 200ms 就停整臂太敏感，演示容易被一根杜邦线打断。
     *   丢线 200ms（MPU6050_LOST_MS）→ 只置 bit4 告警，插补继续；
     *   连续 200 + 700 = 900ms        → 才置 bit2、停插补、hold、**关四路输出**。
     * 短抖能自己过去；真拔线仍在 T4「1 秒内停止输出」内（留 100ms 余量）。
     * 这是演示期取舍，不是 T4 最终安全语义；正式严格验收改 MPU6050_REQUIRED=1。
     * 恢复：f=0 清 bit4/bit2，但**不自动接着跑**——必须等新的 0x20，
     * 避免拔插一次就朝几分钟前的旧目标冲过去。
     * 严格模式 MPU6050_REQUIRED==1 不走这里，仍然 200ms 立即停。 */
    if (f != 0u)
    {
      if (s_mpu_bad_timing == 0u)
      {
        s_mpu_bad_timing = 1u;
        s_ms_mpu_bad     = now;
      }

      if ((uint32_t)(now - s_ms_mpu_bad) >= APP_MPU_STOP_DELAY_MS)
      {
        sensor_fault_enter();        /* 900ms 这一点才开始停 + 关输出（留 100ms 余量） */
      }
    }
    else
    {
      s_mpu_bad_timing = 0u;
      s_sensor_fault   = 0u;         /* 只清故障位；输出仍关，等新指令重新使能 */
    }

#endif
  }

  /* 1) 收：一次把队列取干净 */
  while (link_poll(&fr) == 1)
  {
    dispatch(&fr);
  }

  /* 1.5) T3：上电自动回零
   *
   * 三条设计约束，每条都有理由：
   *   ① 延迟 500ms —— 上电瞬间舵机正从中位往零位爬，这时候再塞一个目标
   *      等于"两只手同时拽"，会抖。等它先稳住。
   *   ② 收到人工接管类指令就取消（0x20/0x21/0x22/0x31/0x33 START）—— 上位机可能比我们快。人的指令永远优先于
   *      自动流程，否则会出现"上位机正命令它去某处，500ms 到了却被拽回零位"。
   *   ③ 走插补不直接跳 —— 直接写目标会让四个关节同时全速冲，冲击大；
   *      而且回零本来就"是一种运动"，走同一条路才能被 T2 的插补器统一管理。
   *
   * 位置也很讲究：必须放在 dispatch 之后 —— 如果这一拍刚好收到 0x20，
   * 它已经把 pending 清掉了，这里就不会再抢一次。
   */
  if ((s_boot_home_pending != 0u) &&
      ((now - s_ms_boot) >= APP_BOOT_HOME_DELAY_MS))
  {
    uint8_t k;

    s_boot_home_pending = 0u;
    s_boot_home_active  = 1u;

    s_mode      = PROTO_MODE_HOMING;
    s_ms_homing = now;

    for (k = 0u; k < ARM_JOINT_NUM; k++)
    {
      s_tgt_x10[k] = (int16_t)((int16_t)g_arm_joint[k].deg_home * 10);
    }
    move_start(ARM_HOMING_MS, PROTO_PROFILE_TRAP);   /* 见 on_mode() 里同样的说明 */
  }

  /* 1.6) 自动回零走完 → 回到手动
   *
   * 不回来的话 s_mode 永远是 HOMING，而 bit5"指令超时"判的是
   * "非手动模式 + 3 秒没收到 0x20"。上位机还没连上就先报超时，
   * 接上线第一眼是个红字，容易被误判成设备坏了。
   *
   * 只处理**自动**回零：人手发的 0x21=2 保持原行为（停在回零态等新目标），
   * 因为那是人的显式意图，不该被我们改回手动。 */
  if ((s_boot_home_active != 0u) &&
      (s_moving == 0u) && (arm_joint_moving() == 0u) &&
      ((now - s_ms_homing) >= APP_HOMING_SHOW_MS))
  {
    s_boot_home_active = 0u;
    s_mode             = PROTO_MODE_MANUAL;
    s_ms_target_rx     = now;        /* 超时计时重新起算 */
  }

  /* 2) 插补节拍 5ms（200Hz）—— 任务书 T2 的硬指标。
   *    ★ 这里**不出帧**，只管把四个关节的目标往前推一小步。
   *    顺序仍是"先插补、再执行层"：反了的话执行层用的是上一拍的旧目标。 */
  if ((int32_t)(now - s_ms_interp) >= (int32_t)ARM_INTERP_TICK_MS)
  {
    uint8_t n;

    /* ★ 用 += 而不是 = now，最多补 3 拍。
     * `= now` 每一拍都把相位往后推一个轮询余量，实测平均 5.1~5.3ms（≈190Hz），
     * T2 的 200Hz 没有余量；而且一次长阻塞后下一拍会“吃掉”整段位移。
     * 补拍上限 3：真落后太多（日志/UART 卡住）时宁可丢拍追平，不要在一个
     * 主循环里堆十几拍 I²C 读角。 */
    for (n = 0u; n < 3u; n++)
    {
      s_ms_interp += ARM_INTERP_TICK_MS;
      interp_tick(s_ms_interp);      /* ① 算出这一拍四个关节各自该到哪 */
      arm_joint_tick(s_ms_interp);   /* ② 底座闭环跑一次，写脉宽 */

      if ((int32_t)(now - s_ms_interp) < (int32_t)ARM_INTERP_TICK_MS)
      {
        break;
      }
    }
    if ((int32_t)(now - s_ms_interp) >= (int32_t)ARM_INTERP_TICK_MS)
    {
      s_ms_interp = now;             /* 落后超过 3 拍：追平，不再补 */
    }
  }

  /* 2.5) 上报节拍 20ms（50Hz）—— 和插补拆开，帧率不跟着插补一起涨（那会淹没 CDC）。
   *      此时 act 是本拍最新的值：interp 每 5ms 就更新过一次，
   *      所以"0x10 报的是隔拍旧值"那个老问题不会回来。 */
  if ((now - s_ms_report) >= APP_REPORT_MS)
  {
    s_ms_report = now;
    send_status();
  }

  /* 3) 发 0x23 心跳（1Hz）。我们自己也要发，不能只回不回。 */
  if ((now - s_ms_hb_tx) >= APP_HB_TX_MS)
  {
    s_ms_hb_tx = now;
    (void)link_send_frame(PROTO_T_HEARTBEAT, &s_hb_seq, PROTO_LEN_HEARTBEAT);
    s_hb_seq++;
  }

  /* 4) 超时判定（正本 §5：保持姿态 + 置 bit5） */
  s_to_target = (uint8_t)((s_mode != PROTO_MODE_MANUAL) &&
                          ((now - s_ms_target_rx) > APP_TGT_TIMEOUT_MS));
  s_to_hb     = (uint8_t)((now - s_ms_hb_rx) > APP_HB_TIMEOUT_MS);
}
