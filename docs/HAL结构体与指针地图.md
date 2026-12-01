# STM32F103 rm_arm：结构体与指针地图

> 适用工程：<code>rm_arm</code>，STM32F103C8T6 Blue Pill、Cortex-M3、HAL + USB Device CDC FS。
> 生成日期：2026-11-28（Asia/Shanghai）。
> 本文只解释“源码里真实存在、和本工程有关”的结构体与指针；F103/HAL/USB 头文件里的完整定义清单见 [工程 TypeDef 全量索引](工程TypeDef全量索引.md)。

## 0. 先把 C 的“对象”翻译成人话

这个工程是 **C，不是 C++**。没有 <code>class</code>、构造器、成员函数，也没有自动出现的 <code>this</code>。可以这样对应：

| C++ 概念 | 本工程 C 的写法 | 例子 |
|---|---|---|
| 类型 / 类模板 | <code>typedef struct { ... } 类型名;</code> | <code>arm_pid_t</code> |
| 对象 / 实例 | 用类型声明变量 | <code>static arm_pid_t s_pid[4];</code> |
| 取对象地址 | <code>&amp;对象</code> | <code>&amp;s_pid[0]</code> |
| 指向对象 | <code>类型 *指针</code> | <code>arm_pid_t *p</code> |
| 访问成员 | <code>p-&gt;成员</code>，等价于 <code>(*p).成员</code> | <code>p-&gt;kp</code> |
| 方法调用 | 普通函数 + 显式对象参数 | <code>arm_pid_step(&amp;s_pid[0], ...)</code> |
| 模块私有单例状态 | 文件内 <code>static</code> 变量 | <code>s_parser</code>、<code>s_sample</code> |

~~~c
typedef struct {
  float kp;
  float integ;
} arm_pid_t;

static arm_pid_t s_pid[4];       /* 4 个真实对象 */
arm_pid_t *p = &s_pid[0];       /* p 不是新对象，只是第 0 个对象的地址 */
p->kp = 1.0f;                    /* 修改 s_pid[0].kp */
~~~

**最关键的一句话：指针本身通常不占一份外设或业务数据，它只是“门牌号”。** 要判断它指向谁，必须看初始化代码把谁的地址赋给了它。

---

## 1. 工程里真正存在的结构体对象总表

“对象存在”分三种：全局/静态对象、栈上临时对象、由静态分配器分配的 USB 类对象。CMSIS 外设寄存器结构是固定地址的内存映射视图，不是 MCU RAM 里另开的一份对象。

| 对象 | 类型 | 生命周期 / 位置 | 它代表什么 | 源码 |
|---|---|---|---|---|
| <code>hi2c1</code> | <code>I2C_HandleTypeDef</code> | 全局，RAM | MPU6050 使用的 I²C1 句柄；<code>Instance</code> 指向 I²C1 寄存器 | [main.c:56](<../Core/Src/main.c#L56>) |
| <code>hi2c2</code> | <code>I2C_HandleTypeDef</code> | 全局，RAM | AS5600 使用的 I²C2 句柄；<code>Instance</code> 指向 I²C2 寄存器 | [main.c:57](<../Core/Src/main.c#L57>) |
| <code>htim2</code> | <code>TIM_HandleTypeDef</code> | 全局，RAM | J1–J4 四路 PWM 的 TIM2 句柄 | [main.c:59](<../Core/Src/main.c#L59>) |
| <code>htim3</code> | <code>TIM_HandleTypeDef</code> | 全局，RAM | TIM3 已配置，但当前没有启动计数；不是 SysTick 时基 | [main.c:60](<../Core/Src/main.c#L60>)、[main.c:733](<../Core/Src/main.c#L733>) |
| <code>huart1</code> | <code>UART_HandleTypeDef</code> | 全局，RAM | 启动文本用的 USART1；启动结束后被 <code>HAL_UART_DeInit()</code> 关闭 | [main.c:62](<../Core/Src/main.c#L62>) |
| <code>hUsbDeviceFS</code> | <code>USBD_HandleTypeDef</code> | 全局，RAM | USB 设备协议栈总句柄 | [usb_device.c:44](<../USB_DEVICE/App/usb_device.c#L44>) |
| <code>hpcd_USB_FS</code> | <code>PCD_HandleTypeDef</code> | 全局，RAM | 最底层 USB FS 外设句柄 | [usbd_conf.c:41](<../USB_DEVICE/Target/usbd_conf.c#L41>) |
| <code>FS_Desc</code> | <code>USBD_DescriptorsTypeDef</code> | 全局，Flash/RAM 数据段 | “如何取设备/字符串描述符”的函数指针表 | [usbd_desc.c:132](<../USB_DEVICE/App/usbd_desc.c#L132>) |
| <code>USBD_CDC</code> | <code>USBD_ClassTypeDef</code> | USB 库全局 | CDC 类驱动回调表 | [usbd_cdc.c:155](<../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c#L155>) |
| <code>USBD_Interface_fops_FS</code> | <code>USBD_CDC_ItfTypeDef</code> | 全局 | 应用层给 CDC 库的 4 个回调函数 | [usbd_cdc_if.c:140](<../USB_DEVICE/App/usbd_cdc_if.c#L140>) |
| 无独立名字的 CDC 类对象 | <code>USBD_CDC_HandleTypeDef</code> | <code>USBD_static_malloc()</code> 的静态池 | CDC 当前收/发状态与缓冲区指针；<code>hUsbDeviceFS.pClassData</code> 指向它 | [usbd_cdc.c:509](<../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c#L509>) |
| <code>g_arm_joint[4]</code> | <code>arm_joint_cfg_t[4]</code> | 全局常量表 | J1–J4 的名称、类型、角度范围、脉宽范围等 | [arm_cfg.c:47](<../Core/Src/arm_cfg.c#L47>) |
| <code>s_pid[4]</code> | <code>arm_pid_t[4]</code> | 文件内静态 | 每关节一个 PID 状态；当前只有 J1 闭环真正使用 | [arm_joint.c:60](<../Core/Src/arm_joint.c#L60>) |
| <code>s_timer[4]</code> | <code>TIM_HandleTypeDef *[4]</code> | 文件内静态指针数组 | 四项都指向同一个 <code>&amp;htim2</code>，不是四个定时器对象 | [arm_pwm.c:39](<../Core/Src/arm_pwm.c#L39>) |
| <code>s_channel[4]</code> | <code>uint32_t[4]</code> | 文件内静态常量 | 分别选 TIM2 CH1–CH4 | [arm_pwm.c:44](<../Core/Src/arm_pwm.c#L44>) |
| <code>s_cfg</code> | <code>kin_ccs_cfg_t</code> | 文件内静态 | CCS 独立对照库的几何参数；固件当前 0x34 不走 CCS，主机测试会调用 setup | [kin_ccs.c:34](<../Core/Src/kin_ccs.c#L34>) |
| <code>s_sample</code> | <code>mpu6050_sample_t</code> | 文件内静态 | 最近一次成功 MPU6050 采样的副本 | [mpu6050.c:75](<../Core/Src/mpu6050.c#L75>) |
| <code>s_parser</code> | <code>proto_parser_t</code> | 文件内静态 | CDC 二进制帧流解析器状态 | [proto_link.c:42](<../Core/Src/proto_link.c#L42>) |
| <code>UserRxBufferFS</code> / <code>UserTxBufferFS</code> | <code>uint8_t[]</code> | 全局字节数组 | CDC 接口默认收/发缓冲区 | [usbd_cdc_if.c:91](<../USB_DEVICE/App/usbd_cdc_if.c#L91>) |
| <code>fr</code> | <code>proto_frame_t</code> | 主循环栈上 | 当前解析出来的一帧 | [proto_app.c:1319](<../Core/Src/proto_app.c#L1319>) |
| <code>xyz</code> / <code>tgt</code> / <code>sol</code> | <code>kin_c2s_in_t</code> / <code>kin_scs_tgt_t</code> / <code>kin_scs_out_t</code> | <code>solve_cart()</code> 栈上 | 0x34 笛卡尔目标 → 球坐标目标 → 关节角结果 | [proto_app.c:778](<../Core/Src/proto_app.c#L778>) |
| <code>pl</code> | <code>plant_t</code> | 仅 PC 仿真测试栈上 | PID 闭环仿真的被控舵机模型；不烧进固件 | [pid_loop_sim.c:93](<../tests/pid_loop_sim.c#L93>) |

---

## 2. 三条必须看懂的指针链

### 2.1 HAL 外设句柄：对象 → 寄存器视图

~~~text
hi2c1  (I2C_HandleTypeDef 对象)
  └─ Instance ───────────────→ I2C1  (I2C_TypeDef 寄存器视图)
       └─ 内部字段 CR1/CR2/DR/... 就是硬件寄存器

调用：HAL_I2C_Mem_Read(&hi2c1, ...)
                         │
                         └─ & 取对象地址；函数不是新建 I2C 对象
~~~

本工程对应关系：

| 句柄 | <code>Instance</code> 实际值 | 硬件 / 引脚 | 赋值位置 |
|---|---|---|---|
| <code>hi2c1</code> | <code>I2C1</code> | MPU6050，PB6/PB7 | [main.c:572](<../Core/Src/main.c#L572>) |
| <code>hi2c2</code> | <code>I2C2</code> | AS5600，PB10/PB11 | [main.c:613](<../Core/Src/main.c#L613>) |
| <code>htim2</code> | <code>TIM2</code> | J1–J4 PWM，PA0–PA3 | [main.c:663](<../Core/Src/main.c#L663>) |
| <code>htim3</code> | <code>TIM3</code> | 已配置、未启动 | [main.c:733](<../Core/Src/main.c#L733>) |
| <code>huart1</code> | <code>USART1</code> | PA9/PA10，115200 8N1 | [main.c:775](<../Core/Src/main.c#L775>) |
| <code>hpcd_USB_FS</code> | <code>USB</code> | PA11/PA12，USB FS Device | [usbd_conf.c:305](<../USB_DEVICE/Target/usbd_conf.c#L305>) |

CMSIS 里的 <code>I2C1</code>、<code>TIM2</code>、<code>USART1</code>、<code>USB</code> 不是 RAM 变量，而是“固定基址指针宏”：

~~~c
#define I2C1   ((I2C_TypeDef *)I2C1_BASE)
#define TIM2   ((TIM_TypeDef *)TIM2_BASE)
#define USB    ((USB_TypeDef *)USB_BASE)
~~~

见 [stm32f103xb.h:647–674](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L647-L674>)。

<code>GPIOA</code>/<code>GPIOB</code>/<code>GPIOC</code> 也是同样的寄存器块指针宏。于是：

~~~c
HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
//            │        │
//            │        └─ 栈上的“本次引脚配置”对象地址
//            └─ GPIOA 寄存器块地址
~~~

### 2.2 PWM：四路输出共用一个 TIM2 对象

~~~text
s_timer[0] ─┐
s_timer[1] ─┼──────────────→ &htim2
s_timer[2] ─┤                  └─ Instance → TIM2 寄存器
s_timer[3] ─┘

s_channel[0..3] = TIM_CHANNEL_1..4
                  J1=PA0, J2=PA1, J3=PA2, J4=PA3
~~~

所以 <code>s_timer[j]</code> 是“使用哪个定时器对象”的指针，<code>s_channel[j]</code> 是“用这个定时器的第几通道”。四路 PWM **不是**四个 <code>TIM_HandleTypeDef</code>。

### 2.3 USB：上层设备句柄与底层 PCD 句柄互相指回

~~~text
hUsbDeviceFS  (USBD_HandleTypeDef)
  ├─ pDesc      → &FS_Desc                    描述符 getter 函数表
  ├─ pClass     → &USBD_CDC                   CDC 类驱动函数表
  ├─ pClassData → USBD_CDC_HandleTypeDef      静态池里的 CDC 运行对象
  │                ├─ RxBuffer → UserRxBufferFS
  │                └─ TxBuffer → 当前发送缓冲区
  ├─ pUserData  → &USBD_Interface_fops_FS     应用给 CDC 的 4 个回调
  └─ pData      → &hpcd_USB_FS                下层 PCD 句柄
                          │
                          ├─ Instance → USB 寄存器
                          ├─ IN_ep[].xfer_buff  → 当前 USB 发送缓冲
                          ├─ OUT_ep[].xfer_buff → 当前 USB 接收缓冲
                          └─ pData → &hUsbDeviceFS  指回上层
~~~

这张图里最容易搞混的四个字段：

- <code>pDesc</code>：不是描述符字节本体，而是“怎么取描述符”的函数表地址。
- <code>pClass</code>：CDC 类驱动回调表地址。
- <code>pClassData</code>：真正的 CDC 类运行对象地址，类型原先是 <code>void *</code>，使用时要强制转换成 <code>USBD_CDC_HandleTypeDef *</code>。
- <code>pData</code>：跨层 Back 指针。USBD 指向 PCD，PCD 又指向 USBD，便于中断从底层回到协议栈。

USB 对象注册顺序见 [usb_device.c:71–83](<../USB_DEVICE/App/usb_device.c#L71-L83>)；两层 <code>pData</code> 互指见 [usbd_conf.c:302–305](<../USB_DEVICE/Target/usbd_conf.c#L302-L305>)。

---

## 3. 当前实际编译的句柄里，哪些字段是指针

I²C/TIM/UART/PCD 的 <code>USE_HAL_*_REGISTER_CALLBACKS</code> 都是 0，见 [stm32f1xx_hal_conf.h:142–156](<../Core/Inc/stm32f1xx_hal_conf.h#L142-L156>)。所以头文件里那些可选的 HAL 回调函数指针成员**没有编译进本工程的 handle 布局**。USB 协议栈自己的三张函数表不受这个开关影响。

| 类型 | 指针字段 | 本工程实际指向 | 注意事项 |
|---|---|---|---|
| <code>I2C_HandleTypeDef</code> | <code>Instance</code> | I²C1/I²C2 寄存器块 | 硬件地址视图 |
|  | <code>pBuffPtr</code> | 当前一次传输的调用者缓冲区 | HAL 运行期设置/清理 |
|  | <code>hdmatx</code>/<code>hdmarx</code> | <code>NULL</code> | 本工程 I²C 不用 DMA |
| <code>TIM_HandleTypeDef</code> | <code>Instance</code> | TIM2/TIM3 寄存器块 | 硬件地址视图 |
|  | <code>hdma[7]</code> | 全 <code>NULL</code> | 本工程 TIM 不用 DMA |
| <code>UART_HandleTypeDef</code> | <code>Instance</code> | USART1 寄存器块 | 启动后 DeInit，但对象仍在 RAM |
|  | <code>pTxBuffPtr</code>/<code>pRxBuffPtr</code> | 中断/DMA 模式下的调用者缓冲 | 当前主要用阻塞发送 |
|  | <code>hdmatx</code>/<code>hdmarx</code> | <code>NULL</code> | 本工程 UART 不用 DMA |
| <code>PCD_HandleTypeDef</code> | <code>Instance</code> | USB 寄存器块 | F1 FS 分支最终是 <code>USB_TypeDef</code> |
|  | <code>pData</code> | <code>&amp;hUsbDeviceFS</code> | 回到 USB 协议栈 |
| <code>USBD_HandleTypeDef</code> | <code>pDesc</code> | <code>&amp;FS_Desc</code> | 描述符 getter 表 |
|  | <code>pClass</code> | <code>&amp;USBD_CDC</code> | CDC 类驱动表 |
|  | <code>pClassData</code> | 静态池中的 CDC handle | 使用前 cast |
|  | <code>pUserData</code> | <code>&amp;USBD_Interface_fops_FS</code> | 应用 CDC 回调表 |
|  | <code>pData</code> | <code>&amp;hpcd_USB_FS</code> | 下层 PCD handle |
| <code>USBD_CDC_HandleTypeDef</code> | <code>RxBuffer</code> | <code>UserRxBufferFS</code> | CDC 初始化时绑定 |
|  | <code>TxBuffer</code> | 当前调用 <code>CDC_Transmit_FS()</code> 的缓冲 | 发送期间必须保持有效 |
| <code>USB_EPTypeDef</code>（PCD 端点成员的实际类型） | <code>xfer_buff</code> | 当前端点传输缓冲 | PCD 中断取它完成 DataIn/DataOut |
| <code>DMA_HandleTypeDef</code> | <code>Instance</code>/<code>DmaBaseAddress</code>/<code>Parent</code> | 本工程没有 DMA 对象 | 只是潜在字段，不能据字段存在就判定用了 DMA |

定义位置：[I2C handle](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2c.h#L185-L243>)、[TIM handle](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L335-L380>)、[UART handle](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_uart.h#L160-L213>)、[PCD handle](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pcd.h#L100-L144>)、[USBD handle](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L237-L261>)、[CDC handle](<../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc/usbd_cdc.h#L111-L124>)、[USB endpoint](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usb.h#L134-L196>)、[DMA handle](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dma.h#L110-L136>)。

---

## 4. 三张 USB 函数指针表：它们不是“设备对象”

| 表对象 | 类型 | 成员是什么 | 谁指向它 |
|---|---|---|---|
| <code>FS_Desc</code> | <code>USBD_DescriptorsTypeDef</code> | 取设备、语言、厂商、产品、序列号、配置、接口描述符的函数 | <code>hUsbDeviceFS.pDesc</code> |
| <code>USBD_CDC</code> | <code>USBD_ClassTypeDef</code> | <code>Init/DeInit/Setup/DataIn/DataOut</code> 等 CDC 类驱动函数 | <code>hUsbDeviceFS.pClass</code> |
| <code>USBD_Interface_fops_FS</code> | <code>USBD_CDC_ItfTypeDef</code> | <code>CDC_Init_FS/DeInit/Control/Receive</code> 四个应用回调 | <code>hUsbDeviceFS.pUserData</code> |

可以理解成“C 里的虚函数表/回调表”：结构体成员不是数据，而是函数地址。调用 <code>pClass-&gt;Setup(...)</code> 时，实际跳到 <code>USBD_CDC_Setup(...)</code>。

**描述符本体不是结构体。** <code>USBD_FS_DeviceDesc</code>、<code>USBD_CDC_CfgFSDesc</code> 等是 <code>uint8_t[]</code> 字节数组；<code>FS_Desc</code> 里的函数只是返回这些数组的地址。

---

## 5. 自定义结构体：字段、实例、指针用途

### 5.1 关节配置 <code>arm_joint_cfg_t</code>

定义：[arm_cfg.h:137](<../Core/Inc/arm_cfg.h#L137>)。

| 字段 | 含义 |
|---|---|
| <code>name</code> | 关节名字符串指针，指向字符串字面量 |
| <code>kind</code> | J1 速度闭环型，J2–J4 位置型 |
| <code>deg_min/deg_max/deg_home</code> | 角度范围与回零角 |
| <code>us_at_deg_min/us_at_deg_max/us_stop</code> | 角度端点、停止脉宽 |
| <code>us_per_dps</code> | 速度型 J1 的速度 → 脉宽偏置比例 |

实例：<code>const arm_joint_cfg_t g_arm_joint[4]</code>。
指针用法：<code>const arm_joint_cfg_t *c = &amp;g_arm_joint[j]</code>；只读配置，不复制、不修改。

### 5.2 PID <code>arm_pid_t</code>

定义：[arm_pid.h:39](<../Core/Inc/arm_pid.h#L39>)。

- 参数段：<code>kp/ki/kd/dt_s/out_max/i_max/deadband/d_tau_s/d_max</code>。
- 状态段：<code>integ/prev_meas/d_state/started/sat</code>。
- 实例：<code>static arm_pid_t s_pid[ARM_JOINT_NUM]</code>，每关节一个对象。
- 指针用法：<code>arm_pid_reset(&amp;s_pid[j])</code>、<code>arm_pid_step(&amp;s_pid[j], ...)</code>。函数显式拿到对象地址，才能原地更新积分与滤波状态。

这就是“没有 this 的类方法”：<code>p</code> 相当于显式传入的 <code>this</code>。

### 5.3 协议帧与解析器

| 类型 | 字段 | 实例 / 用途 |
|---|---|---|
| <code>proto_frame_t</code> | <code>type</code>、<code>len</code>、<code>payload[]</code> | 解析结果对象；<code>payload</code> 是数组，传参时衰减为指针 |
| <code>proto_parser_t</code> | <code>buf[]</code>、<code>cnt</code>、<code>n_sof/n_len/n_crc/n_ok</code> | 静态解析器状态，跨多次调用保存半包数据与统计 |

定义：[proto.h:254](<../Core/Inc/proto.h#L254>)、[proto.h:292](<../Core/Inc/proto.h#L292>)。
关键指针：

- <code>proto_parser_reset(&amp;s_parser)</code>：指向静态解析器。
- <code>proto_parser_push(&amp;s_parser, byte, &amp;fr)</code>：第一个指针是解析器状态，第二个指针是“把完整帧写到这里”。
- <code>link_send_frame(type, payload, len)</code>：<code>payload</code> 指向调用方字节；链路层组帧到 <code>s_tx_buf</code> 或 <code>s_pending</code>，不是长期保存调用方指针，见 [proto_link.c:207–251](<../Core/Src/proto_link.c#L207-L251>)。

### 5.4 MPU6050 采样 <code>mpu6050_sample_t</code>

定义：[mpu6050.h:127](<../Core/Inc/mpu6050.h#L127>)。

- 原始量：<code>ax/ay/az/gx/gy/gz/temp</code>。
- 物理量：<code>*_g/*_dps/pitch_deg</code>。
- 时间：<code>ms</code>。
- 静态实例 <code>s_sample</code> 保存“最近一次成功采样”。
- <code>mpu6050_get_sample(mpu6050_sample_t *out)</code> 的 <code>out</code> 指向调用者的输出对象；函数把内部采样副本复制过去，见 [mpu6050.h:182](<../Core/Inc/mpu6050.h#L182>)。

### 5.5 运动学结构体

| 类型 | 角色 | 实例 / 指针 |
|---|---|---|
| <code>kin_c2s_in_t</code> | 笛卡尔目标点 mm | <code>xyz</code>；以 <code>const kin_c2s_in_t *</code> 输入 |
| <code>kin_scs_tgt_t</code> | 球坐标目标 θ/d/α | <code>tgt</code>；以 <code>const kin_scs_tgt_t *</code> 输入 |
| <code>kin_scs_out_t</code> | 解出的 J1/J2/J3 角 | <code>sol</code>；以 <code>kin_scs_out_t *</code> 输出 |
| <code>kin_ccs_cfg_t</code> | CCS 独立库几何/映射参数 | 静态 <code>s_cfg</code>；setup 时从调用方配置复制 |
| <code>kin_ccs_out_t</code> | CCS 解出的 J1/J2/J3 角 | 独立对照库输出；当前固件 0x34 不调用 CCS |

当前 0x34 的真实链路是：

~~~text
proto_app.solve_cart()
  → kin_c2s_deg(&xyz, ..., &theta, &d_mm, &alpha)
  → kin_scs_solve(&tgt, &sol)
~~~

<code>kin_ccs</code> 是为交叉验证保留的独立笛卡尔解算库，主机测试会调用 <code>kin_ccs_setup()</code>。不要把“源码里存在”误认为“当前 0x34 正在调用”。

### 5.6 PC 测试专用 <code>plant_t</code>

定义：[pid_loop_sim.c:56](<../tests/pid_loop_sim.c#L56>)。
字段 <code>deg/w_dps/u_hold</code> 分别表示被控对象角度、角速度、上一 PWM 周期保持的脉宽。
实例是测试函数栈上的 <code>pl</code>；<code>plant_step(&amp;pl, ...)</code> 原地推进仿真。它不属于 STM32 固件运行对象。

---

## 6. 函数参数里的指针：分别在指向谁

| 表达式 / 参数 | 指向对象 | 用途 | 源码 |
|---|---|---|---|
| <code>&amp;hi2c1</code> / <code>&amp;hi2c2</code> | 全局 I²C handle | HAL 原地使用/更新句柄 | [main.c:572](<../Core/Src/main.c#L572>) |
| <code>&amp;htim2</code> | 全局 TIM2 handle | 配置、启动、写 CCR | [arm_pwm.c:41](<../Core/Src/arm_pwm.c#L41>) |
| <code>&amp;huart1</code> | 全局 UART handle | 初始化、发送、DeInit | [main.c:775](<../Core/Src/main.c#L775>) |
| <code>&amp;hUsbDeviceFS</code> | USB 协议栈总 handle | 注册类、接口、收发 | [usb_device.c:71](<../USB_DEVICE/App/usb_device.c#L71>) |
| <code>&amp;hpcd_USB_FS</code> | 底层 USB PCD handle | USB 中断与端点操作 | [stm32f1xx_it.c:205](<../Core/Src/stm32f1xx_it.c#L205>) |
| <code>&amp;FS_Desc</code> | 描述符函数表 | 初始化 <code>pDesc</code> | [usb_device.c:71](<../USB_DEVICE/App/usb_device.c#L71>) |
| <code>&amp;USBD_CDC</code> | CDC 类函数表 | 初始化 <code>pClass</code> | [usb_device.c:75](<../USB_DEVICE/App/usb_device.c#L75>) |
| <code>&amp;USBD_Interface_fops_FS</code> | CDC 应用函数表 | 初始化 <code>pUserData</code> | [usb_device.c:79](<../USB_DEVICE/App/usb_device.c#L79>) |
| <code>hcdc</code> | <code>pClassData</code> 指向的 CDC 对象 | 访问 <code>TxState/RxBuffer/TxBuffer</code> | [proto_link.c:72](<../Core/Src/proto_link.c#L72>) |
| <code>pdev</code> | <code>&amp;hUsbDeviceFS</code> | USB 库内部总句柄参数 | [usbd_core.c](<../Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c>) |
| <code>hpcd</code> | <code>&amp;hpcd_USB_FS</code> | PCD HAL 内部句柄参数 | [stm32f1xx_hal_pcd.c](<../Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_pcd.c>) |
| <code>c</code> in <code>arm_joint.c</code> | <code>&amp;g_arm_joint[j]</code> | 只读关节配置 | [arm_joint.c:101](<../Core/Src/arm_joint.c#L101>) |
| <code>p</code> in PID | <code>&amp;s_pid[j]</code> | 原地更新 PID 参数/状态 | [arm_pid.h:73](<../Core/Inc/arm_pid.h#L73>) |
| <code>out</code> in parser | <code>&amp;fr</code> | 输出完整帧 | [proto.h:312](<../Core/Inc/proto.h#L312>) |
| <code>out</code> in MPU getter | 调用者的 <code>mpu6050_sample_t</code> | 输出采样副本 | [mpu6050.h:182](<../Core/Inc/mpu6050.h#L182>) |
| <code>cfg</code> in CCS setup | 调用方临时 <code>kin_ccs_cfg_t</code> | 读取并复制到内部 <code>s_cfg</code> | [kin_ccs.h:116](<../Core/Inc/kin_ccs.h#L116>) |
| <code>q</code> in CCS FK | 调用方 <code>kin_ccs_out_t</code> | 只读输入关节角 | [kin_ccs.h:148](<../Core/Inc/kin_ccs.h#L148>) |
| <code>out</code> in CCS solve | 调用方 <code>kin_ccs_out_t</code> | 输出关节角 | [kin_ccs.h:140](<../Core/Inc/kin_ccs.h#L140>) |
| <code>tgt</code>/<code>out</code> in SCS solve | <code>&amp;tgt</code>/<code>&amp;sol</code> | 球坐标输入、关节角输出 | [kin_scs.h:129](<../Core/Inc/kin_scs.h#L129>) |
| <code>theta/d/alpha</code> in C2S | 调用方局部 <code>float</code> | 标量输出，不是结构体 | [kin_c2s.h:103](<../Core/Inc/kin_c2s.h#L103>) |
| <code>d_min/d_max</code> in SCS reach | 调用方局部 <code>float</code> | 可达范围输出 | [kin_scs.h:121](<../Core/Inc/kin_scs.h#L121>) |

---

## 7. 配置结构体：为什么有的是临时对象，有的却保存在 handle 里

| 类型 | 工程中的对象 | 保存多久 | 有无指针成员 |
|---|---|---|---|
| <code>GPIO_InitTypeDef</code> | 局部 <code>GPIO_InitStruct</code> | 函数栈上，HAL 读完写寄存器后失效 | 无 |
| <code>RCC_OscInitTypeDef</code> | 局部 <code>RCC_OscInitStruct</code> | <code>SystemClock_Config()</code> 栈上 | 无；内嵌 PLL 配置 |
| <code>RCC_PLLInitTypeDef</code> | <code>RCC_OscInitStruct.PLL</code> | 随局部配置对象 | 无 |
| <code>RCC_ClkInitTypeDef</code> | 局部 <code>RCC_ClkInitStruct</code> | 栈上 | 无 |
| <code>I2C_InitTypeDef</code> | <code>hi2c1.Init</code>/<code>hi2c2.Init</code> | 跟随全局 handle，长期保存 | 无 |
| <code>TIM_Base_InitTypeDef</code> | <code>htim2.Init</code>/<code>htim3.Init</code> | 跟随全局 handle | 无 |
| <code>TIM_OC_InitTypeDef</code> | 局部 <code>sConfigOC</code> | 配置通道时临时 | 无 |
| <code>TIM_ClockConfigTypeDef</code> | 局部 <code>sClockSourceConfig</code> | 配置时钟源时临时 | 无 |
| <code>TIM_MasterConfigTypeDef</code> | 局部 <code>sMasterConfig</code> | 配置主从模式时临时 | 无 |
| <code>UART_InitTypeDef</code> | <code>huart1.Init</code> | 跟随全局 handle | 无 |
| <code>PCD_InitTypeDef</code> | <code>hpcd_USB_FS.Init</code> | F1 FS 下别名到 <code>USB_CfgTypeDef</code> | 无 |
| <code>PCD_EPTypeDef</code> | <code>hpcd_USB_FS.IN_ep/OUT_ep[8]</code> | F1 FS 下别名到 <code>USB_EPTypeDef</code> | 有 <code>xfer_buff</code> |
| <code>DMA_InitTypeDef</code> | 本工程无 DMA handle | 不使用 | 无 |

记忆方法：

- 名字叫 <code>Init</code> 的不一定都是临时对象；作为 handle 成员的 <code>handle.Init</code> 会长期存在。
- 名字叫局部 <code>xxxInitStruct</code> 的通常是“本次配置输入”，HAL 返回后不保留它的地址。
- 配置最终落到两个地方之一：handle 的 <code>Init</code> 成员，或硬件寄存器。

---

## 8. 没有 typedef struct 的“模块对象”

C 工程里很多模块状态并不打包成结构体，而是散落的文件内 <code>static</code> 变量。它们也构成模块级单例状态：

| 模块 | 主要静态状态 | 说明 |
|---|---|---|
| [arm_joint.c:57](<../Core/Src/arm_joint.c#L57>) | <code>s_tgt_deg[]</code>、<code>s_ff_dps[]</code>、<code>s_manual[]</code>、<code>s_pid[]</code>、底座故障/最近角/误差/失败计数 | 四关节模块私有运行状态 |
| [arm_pwm.c:39](<../Core/Src/arm_pwm.c#L39>) | <code>s_timer[]</code>、<code>s_channel[]</code> | 执行层只认 TIM2 与通道 |
| [as5600.c:91](<../Core/Src/as5600.c#L91>) | <code>s_present</code>、<code>s_last_probe_ms</code>、<code>s_fail_cnt</code> | 编码器在线/探测/故障恢复 |
| [mpu6050.c:75](<../Core/Src/mpu6050.c#L75>) | <code>s_sample</code>、在线/有效/失败计数/重连时刻/俯仰/零偏标定状态 | 传感器模块私有状态 |
| [kin_ccs.c:34](<../Core/Src/kin_ccs.c#L34>) | <code>s_cfg</code>、<code>s_ready</code> | 独立 CCS 库配置状态 |
| [proto_link.c:37](<../Core/Src/proto_link.c#L37>) | <code>s_rx[]</code>、读写索引、溢出计数、<code>s_parser</code>、<code>s_tx_buf</code>、<code>s_pending</code>、待发长度、丢弃计数、USB 状态 | 链路层单例收发状态 |
| [proto_app.c:115](<../Core/Src/proto_app.c#L115>) | <code>s_tgt_x10[]</code>、模式/故障/超时、插补段起点/时长/曲线/本拍时间、心跳/回零/调试状态 | 协议应用状态机 |
| [main.c:113](<../Core/Src/main.c#L113>) | <code>s_log_buf[]</code>、<code>s_cdc_text_buf[]</code>、日志长度/掩码、<code>s_reset_cause</code>；<code>key_scan()</code>/<code>t0_loop()</code> 内函数静态消抖与 LED 状态 | <code>s_reset_cause</code> 是指向复位原因字符串字面量的指针；CDC 文本缓冲发送期间不能改动 |
| [usbd_cdc_if.c:91](<../USB_DEVICE/App/usbd_cdc_if.c#L91>) | <code>UserRxBufferFS</code>、<code>UserTxBufferFS</code>、<code>s_host_open</code> | CDC 应用缓冲与主机打开状态 |

因此，“这个模块有几个对象”不能只用结构体变量数量回答；还要看它的静态数组和标量状态。

---

## 9. 调试时如何判断一个指针到底指向谁

按下面顺序追，基本不会迷路：

1. **先找声明**：<code>类型 *p</code> 只说明 p 能指向哪种对象，不说明它当前指向谁。
2. **再找赋值**：搜索 <code>p = &amp;xxx</code>、<code>p-&gt;field = &amp;yyy</code> 或初始化列表。
3. **看生命周期**：目标在 Flash、全局 RAM、静态池，还是栈上？栈上对象函数返回后地址就失效。
4. **看 const**：<code>const T *p</code> 表示通过 p 不能改目标；不表示目标本身一定在 Flash。
5. **看 void * 的 cast**：<code>pClassData</code> 原先是 <code>void *</code>，只有知道“这里存的是 CDC handle”后才能 cast。
6. **看寄存器别名**：<code>Instance</code> 指向 CMSIS 寄存器结构时，访问字段就是访问固定地址硬件寄存器。
7. **看回调表**：成员是 <code>void (*fn)(...)</code> 时，它是函数地址，不是数据对象地址。

最常见的坑：

- 把 <code>s_timer[0]</code> 当成定时器对象：它只是 <code>&amp;htim2</code>。
- 把 <code>pClassData</code> 当成空指针：它配置 CDC 后会指向静态池里的真实对象。
- 把 <code>pClass</code> 和 <code>pClassData</code> 混了：前者是函数表，后者是运行对象。
- 把 <code>pData</code> 都理解成“用户数据”：USBD/PCD 的 <code>pData</code> 是跨层句柄 Back 指针。
- 看到 HAL 头文件里有 DMA/回调成员，就以为工程用了：本工程 I²C/TIM/UART 的 DMA 指针全为 NULL，HAL register callback 开关为 0。
- 把 CMSIS 的 <code>I2C1</code> 当成普通全局变量：它是指定寄存器基址的指针宏。
- 把“源码中定义了 CCS”当成“0x34 调用了 CCS”：当前 0x34 实际走 C2S → SCS，CCS 是独立对照库。

---

## 10. 覆盖范围与边界

- 已覆盖：<code>Core</code>、<code>USB_DEVICE</code>、<code>tests</code> 中全部自定义 <code>typedef struct</code>；本工程实际创建/嵌套/引用的 HAL、CMSIS、USB 结构体；关键指针成员、函数参数和静态模块状态。
- 未混入：<code>typedef enum</code>、<code>typedef union</code>、普通标量 typedef。它们不是本次“结构体”范围。
- 条件编译提醒：F103C8 使用 <code>stm32f103xb.h</code> 与 <code>core_cm3.h</code>；F105/F107 的 PLL2、USB OTG、其他芯片变体不能套到本工程。
- 本文是源码级静态盘点，不代表已上板验证；没有烧录、没有给舵机上电、没有移动机械臂。
