# 工程 TypeDef 全量索引

> 适用：STM32F103C8T6 Blue Pill、Cortex-M3、HAL + USB Device CDC FS。
> 生成日期：2026-11-28（Asia/Shanghai）。
> 详细“每个对象/指针指向谁”见 [结构体与指针地图](HAL结构体与指针地图.md)。

## 1. 口径与数量

- 扫描 **136** 个相关 <code>.h/.c</code> 文件：<code>Core</code>、<code>USB_DEVICE</code>、<code>tests</code>、F1 HAL 头文件、USB Device Library、<code>stm32f1xx.h</code>、<code>stm32f103xb.h</code>、<code>core_cm3.h</code>。
- 共索引 **189** 条合法的 <code>typedef struct</code> 定义：其中 <code>Core</code> 自定义 **10** 个、<code>tests</code> 自定义 **1** 个，其余为 ST HAL/CMSIS/USB 库类型。原始结构块扫描为 193 条，排除 4 个匿名 union 位域成员别名 <code>b</code>；同时保留 <code>ETH_DMARxFrameInfos</code>、<code>USBD_SetupReqTypedef</code> 这两个不以 <code>TypeDef</code> 结尾的合法别名。
- 这里统计的是“源码定义条目”，不等于“编译后都实例化”。同名条件变体可能在不同头文件各有一条；例如 bxCAN 与旧 CAN 类型。
- **不包含** <code>typedef enum</code>、<code>typedef union</code>、普通标量 typedef，以及 libc 的 <code>struct stat/struct tms</code>。
- F103C8 的设备头是 <code>stm32f103xb.h</code>，内核头是 <code>core_cm3.h</code>；不要把 F105/F107、F4、USB OTG 的结构体布局套到本工程。
- “实际引用/嵌套”表示本工程业务代码、全局 handle 或库对象确实用到；“库中定义·未实例化”只是头文件里有，当前没有创建对象。

## 2. 本工程优先要掌握的 11 个自定义结构体

| 类型 | 角色 | 实际实例 / 生命周期 | 定义 |
|---|---|---|---|
| <code>arm_joint_cfg_t</code> | 四关节只读配置表 | 全局 <code>const g_arm_joint[4]</code> | [Core/Inc/arm_cfg.h:137](<../Core/Inc/arm_cfg.h#L137>) |
| <code>arm_pid_t</code> | J1 PID 参数与运行状态 | 静态 <code>s_pid[4]</code>；当前 J1 闭环使用 | [Core/Inc/arm_pid.h:39](<../Core/Inc/arm_pid.h#L39>) |
| <code>kin_c2s_in_t</code> | 笛卡尔目标输入 | <code>solve_cart()</code> 局部 <code>xyz</code> | [Core/Inc/kin_c2s.h:70](<../Core/Inc/kin_c2s.h#L70>) |
| <code>kin_ccs_cfg_t</code> | 独立 CCS 库几何配置 | 静态 <code>s_cfg</code>；生产未 setup，测试使用 | [Core/Inc/kin_ccs.h:80](<../Core/Inc/kin_ccs.h#L80>) |
| <code>kin_ccs_out_t</code> | CCS 三关节角输出/FK 输入 | 当前生产无实例；仅 CCS 测试 | [Core/Inc/kin_ccs.h:99](<../Core/Inc/kin_ccs.h#L99>) |
| <code>kin_scs_tgt_t</code> | 球坐标目标 | <code>solve_cart()</code> 局部 <code>tgt</code> | [Core/Inc/kin_scs.h:87](<../Core/Inc/kin_scs.h#L87>) |
| <code>kin_scs_out_t</code> | SCS 三关节角解/FK 输入 | <code>solve_cart()</code> 局部 <code>sol</code> | [Core/Inc/kin_scs.h:95](<../Core/Inc/kin_scs.h#L95>) |
| <code>mpu6050_sample_t</code> | MPU6050 最近成功采样快照 | 静态 <code>s_sample</code> + 调用者局部输出 | [Core/Inc/mpu6050.h:127](<../Core/Inc/mpu6050.h#L127>) |
| <code>proto_frame_t</code> | 一帧二进制协议的值对象 | 主循环局部 <code>fr</code> 等临时帧对象 | [Core/Inc/proto.h:254](<../Core/Inc/proto.h#L254>) |
| <code>proto_parser_t</code> | CDC 字节流解析状态 | 静态 <code>s_parser</code> | [Core/Inc/proto.h:292](<../Core/Inc/proto.h#L292>) |
| <code>plant_t</code> | PC PID 仿真被控对象 | PC 仿真局部 <code>pl</code>，不进固件 | [tests/pid_loop_sim.c:56](<../tests/pid_loop_sim.c#L56>) |

## 3. 本工程实际引用或嵌套的 HAL / CMSIS / USB 类型速查

| 类型 | 在本工程中的角色 | 定义 |
|---|---|---|
| <code>SCB_Type</code> | Cortex-M3 系统控制块寄存器视图 | [Drivers/CMSIS/Core/Include/core_cm3.h:374](<../Drivers/CMSIS/Core/Include/core_cm3.h#L374>) |
| <code>DMA_Channel_TypeDef</code> | DMA 通道寄存器视图 | [Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h:290](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L290>) |
| <code>DMA_TypeDef</code> | DMA 控制器寄存器视图 | [Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h:298](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L298>) |
| <code>GPIO_TypeDef</code> | GPIO 寄存器视图 | [Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h:357](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L357>) |
| <code>I2C_TypeDef</code> | I²C 寄存器视图 | [Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h:384](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L384>) |
| <code>RCC_TypeDef</code> | RCC 寄存器视图 | [Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h:423](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L423>) |
| <code>TIM_TypeDef</code> | TIM 寄存器视图 | [Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h:476](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L476>) |
| <code>USART_TypeDef</code> | USART 寄存器视图 | [Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h:506](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L506>) |
| <code>USB_TypeDef</code> | USB FS 寄存器视图 | [Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h:521](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L521>) |
| <code>DMA_InitTypeDef</code> | DMA_HandleTypeDef.Init；本工程无实例 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dma.h:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dma.h#L47>) |
| <code>DMA_HandleTypeDef</code> | 潜在 DMA 句柄；本工程无实例 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dma.h:110](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dma.h#L110>) |
| <code>GPIO_InitTypeDef</code> | 引脚配置临时对象 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_gpio.h:46](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_gpio.h#L46>) |
| <code>I2C_InitTypeDef</code> | hi2c1/hi2c2.Init | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2c.h:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2c.h#L47>) |
| <code>I2C_HandleTypeDef</code> | hi2c1、hi2c2 全局句柄 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2c.h:187](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2c.h#L187>) |
| <code>PCD_HandleTypeDef</code> | hpcd_USB_FS 底层 USB 句柄 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pcd.h:103](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pcd.h#L103>) |
| <code>RCC_OscInitTypeDef</code> | 振荡器/PLL 配置临时对象 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc_ex.h:226](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc_ex.h#L226>) |
| <code>RCC_PLLInitTypeDef</code> | 内嵌 PLL 配置 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc.h:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc.h#L47>) |
| <code>RCC_ClkInitTypeDef</code> | 系统/总线时钟配置临时对象 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc.h:62](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc.h#L62>) |
| <code>TIM_Base_InitTypeDef</code> | htim2/htim3.Init | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h:46](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L46>) |
| <code>TIM_OC_InitTypeDef</code> | PWM 通道配置临时对象 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h:79](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L79>) |
| <code>TIM_ClockConfigTypeDef</code> | TIM 时钟源配置临时对象 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h:198](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L198>) |
| <code>TIM_MasterConfigTypeDef</code> | TIM 主从配置临时对象 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h:231](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L231>) |
| <code>TIM_HandleTypeDef</code> | htim2、htim3 全局句柄 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h:337](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L337>) |
| <code>UART_InitTypeDef</code> | huart1.Init | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_uart.h:46](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_uart.h#L46>) |
| <code>UART_HandleTypeDef</code> | huart1 全局句柄 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_uart.h:160](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_uart.h#L160>) |
| <code>USB_CfgTypeDef</code> | PCD_InitTypeDef 的实际底层配置 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usb.h:93](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usb.h#L93>) |
| <code>USB_EPTypeDef</code> | PCD_EPTypeDef 的实际底层端点对象 | [Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usb.h:134](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usb.h#L134>) |
| <code>USBD_CDC_ItfTypeDef</code> | USBD_Interface_fops_FS 应用回调表 | [Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc/usbd_cdc.h:101](<../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc/usbd_cdc.h#L101>) |
| <code>USBD_CDC_HandleTypeDef</code> | pClassData 指向的 CDC 运行对象 | [Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc/usbd_cdc.h:111](<../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc/usbd_cdc.h#L111>) |
| <code>USBD_SetupReqTypedef</code> | hUsbDeviceFS.request 内嵌控制请求 | [Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h:159](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L159>) |
| <code>USBD_ClassTypeDef</code> | USBD_CDC 类回调表 | [Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h:170](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L170>) |
| <code>USBD_DescriptorsTypeDef</code> | FS_Desc 描述符 getter 表 | [Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h:212](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L212>) |
| <code>USBD_EndpointTypeDef</code> | hUsbDeviceFS.ep_in/out 内嵌端点状态 | [Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h:227](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L227>) |
| <code>USBD_HandleTypeDef</code> | hUsbDeviceFS 协议栈总句柄 | [Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h:237](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L237>) |

### 3.1 F1 USB FS 的三个重要 typedef 别名

它们不是新的 struct 定义，而是把 PCD 名称映射到 F1 LL USB 的真实结构：

| PCD 别名 | 实际类型 | 定义 |
|---|---|---|
| <code>PCD_TypeDef</code> | <code>USB_TypeDef</code> | [stm32f1xx_hal_pcd.h:92](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pcd.h#L92>) |
| <code>PCD_InitTypeDef</code> | <code>USB_CfgTypeDef</code> | [stm32f1xx_hal_pcd.h:93](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pcd.h#L93>) |
| <code>PCD_EPTypeDef</code> | <code>USB_EPTypeDef</code> | [stm32f1xx_hal_pcd.h:94](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pcd.h#L94>) |

本工程配置的是 <code>USB</code>（F1 USB FS Device IP），不是 <code>USB_OTG_FS</code>。因此 OTG 分支不适用。

## 4. 全量定义索引（按文件分组）

下面每一条都指向源码中的 <code>struct</code> 定义起始行。状态列只用于快速过滤，完整语义仍以条件编译和实际实例为准。

### Core/Inc/arm_cfg.h

- <code>arm_joint_cfg_t</code> — 业务·实际 — [定义:137](<../Core/Inc/arm_cfg.h#L137>)；四关节只读配置表

### Core/Inc/arm_pid.h

- <code>arm_pid_t</code> — 业务·实际 — [定义:39](<../Core/Inc/arm_pid.h#L39>)；J1 PID 参数与运行状态

### Core/Inc/kin_c2s.h

- <code>kin_c2s_in_t</code> — 业务·实际 — [定义:70](<../Core/Inc/kin_c2s.h#L70>)；笛卡尔目标输入

### Core/Inc/kin_ccs.h

- <code>kin_ccs_cfg_t</code> — 业务·实际 — [定义:80](<../Core/Inc/kin_ccs.h#L80>)；独立 CCS 库几何配置
- <code>kin_ccs_out_t</code> — 业务·实际 — [定义:99](<../Core/Inc/kin_ccs.h#L99>)；CCS 三关节角输出/FK 输入

### Core/Inc/kin_scs.h

- <code>kin_scs_tgt_t</code> — 业务·实际 — [定义:87](<../Core/Inc/kin_scs.h#L87>)；球坐标目标
- <code>kin_scs_out_t</code> — 业务·实际 — [定义:95](<../Core/Inc/kin_scs.h#L95>)；SCS 三关节角解/FK 输入

### Core/Inc/mpu6050.h

- <code>mpu6050_sample_t</code> — 业务·实际 — [定义:127](<../Core/Inc/mpu6050.h#L127>)；MPU6050 最近成功采样快照

### Core/Inc/proto.h

- <code>proto_frame_t</code> — 业务·实际 — [定义:254](<../Core/Inc/proto.h#L254>)；一帧二进制协议的值对象
- <code>proto_parser_t</code> — 业务·实际 — [定义:292](<../Core/Inc/proto.h#L292>)；CDC 字节流解析状态
--------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

### Drivers/CMSIS/Core/Include/core_cm3.h

- <code>NVIC_Type</code> — Cortex-M3 内核视图 — [定义:340](<../Drivers/CMSIS/Core/Include/core_cm3.h#L340>)
- <code>SCB_Type</code> — Cortex-M3 内核视图 — [定义:374](<../Drivers/CMSIS/Core/Include/core_cm3.h#L374>)；Cortex-M3 系统控制块寄存器视图
- <code>SCnSCB_Type</code> — Cortex-M3 内核视图 — [定义:655](<../Drivers/CMSIS/Core/Include/core_cm3.h#L655>)
- <code>SysTick_Type</code> — Cortex-M3 内核视图 — [定义:694](<../Drivers/CMSIS/Core/Include/core_cm3.h#L694>)
- <code>ITM_Type</code> — Cortex-M3 内核视图 — [定义:746](<../Drivers/CMSIS/Core/Include/core_cm3.h#L746>)
- <code>DWT_Type</code> — Cortex-M3 内核视图 — [定义:849](<../Drivers/CMSIS/Core/Include/core_cm3.h#L849>)
- <code>TPI_Type</code> — Cortex-M3 内核视图 — [定义:996](<../Drivers/CMSIS/Core/Include/core_cm3.h#L996>)
- <code>MPU_Type</code> — Cortex-M3 内核视图 — [定义:1158](<../Drivers/CMSIS/Core/Include/core_cm3.h#L1158>)
- <code>CoreDebug_Type</code> — Cortex-M3 内核视图 — [定义:1254](<../Drivers/CMSIS/Core/Include/core_cm3.h#L1254>)

### Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h

- <code>ADC_TypeDef</code> — F103 寄存器视图 — [定义:143](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L143>)
- <code>ADC_Common_TypeDef</code> — F103 寄存器视图 — [定义:167](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L167>)
- <code>BKP_TypeDef</code> — F103 寄存器视图 — [定义:180](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L180>)
- <code>CAN_TxMailBox_TypeDef</code> — F103 寄存器视图 — [定义:202](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L202>)
- <code>CAN_FIFOMailBox_TypeDef</code> — F103 寄存器视图 — [定义:214](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L214>)
- <code>CAN_FilterRegister_TypeDef</code> — F103 寄存器视图 — [定义:226](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L226>)
- <code>CAN_TypeDef</code> — F103 寄存器视图 — [定义:236](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L236>)
- <code>CRC_TypeDef</code> — F103 寄存器视图 — [定义:266](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L266>)
- <code>DBGMCU_TypeDef</code> — F103 寄存器视图 — [定义:280](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L280>)
- <code>DMA_Channel_TypeDef</code> — 寄存器视图·实际 — [定义:290](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L290>)；DMA 通道寄存器视图
- <code>DMA_TypeDef</code> — 寄存器视图·实际 — [定义:298](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L298>)；DMA 控制器寄存器视图
- <code>EXTI_TypeDef</code> — F103 寄存器视图 — [定义:310](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L310>)
- <code>FLASH_TypeDef</code> — F103 寄存器视图 — [定义:324](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L324>)
- <code>OB_TypeDef</code> — F103 寄存器视图 — [定义:341](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L341>)
- <code>GPIO_TypeDef</code> — 寄存器视图·实际 — [定义:357](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L357>)；GPIO 寄存器视图
- <code>AFIO_TypeDef</code> — F103 寄存器视图 — [定义:372](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L372>)
- <code>I2C_TypeDef</code> — 寄存器视图·实际 — [定义:384](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L384>)；I²C 寄存器视图
- <code>IWDG_TypeDef</code> — F103 寄存器视图 — [定义:401](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L401>)
- <code>PWR_TypeDef</code> — F103 寄存器视图 — [定义:413](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L413>)
- <code>RCC_TypeDef</code> — 寄存器视图·实际 — [定义:423](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L423>)；RCC 寄存器视图
- <code>RTC_TypeDef</code> — F103 寄存器视图 — [定义:443](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L443>)
- <code>SPI_TypeDef</code> — F103 寄存器视图 — [定义:461](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L461>)
- <code>TIM_TypeDef</code> — 寄存器视图·实际 — [定义:476](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L476>)；TIM 寄存器视图
- <code>USART_TypeDef</code> — 寄存器视图·实际 — [定义:506](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L506>)；USART 寄存器视图
- <code>USB_TypeDef</code> — 寄存器视图·实际 — [定义:521](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L521>)；USB FS 寄存器视图
- <code>WWDG_TypeDef</code> — F103 寄存器视图 — [定义:556](<../Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f103xb.h#L556>)

### Drivers/STM32F1xx_HAL_Driver/Inc/Legacy/stm32f1xx_hal_can_ex_legacy.h

- <code>CAN_FilterConfTypeDef</code> — 库中定义·未实例化 — [定义:50](<../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy/stm32f1xx_hal_can_ex_legacy.h#L50>)

### Drivers/STM32F1xx_HAL_Driver/Inc/Legacy/stm32f1xx_hal_can_legacy.h

- <code>CAN_InitTypeDef</code> — 库中定义·未实例化 — [定义:69](<../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy/stm32f1xx_hal_can_legacy.h#L69>)
- <code>CanTxMsgTypeDef</code> — 库中定义·未实例化 — [定义:110](<../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy/stm32f1xx_hal_can_legacy.h#L110>)
- <code>CanRxMsgTypeDef</code> — 库中定义·未实例化 — [定义:135](<../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy/stm32f1xx_hal_can_legacy.h#L135>)
- <code>CAN_HandleTypeDef</code> — 库中定义·未实例化 — [定义:166](<../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy/stm32f1xx_hal_can_legacy.h#L166>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_adc_ex.h

- <code>ADC_InjectionConfTypeDef</code> — 库中定义·未实例化 — [定义:54](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_adc_ex.h#L54>)
- <code>ADC_MultiModeTypeDef</code> — 库中定义·未实例化 — [定义:115](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_adc_ex.h#L115>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_adc.h

- <code>ADC_InitTypeDef</code> — 库中定义·未实例化 — [定义:51](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_adc.h#L51>)
- <code>ADC_ChannelConfTypeDef</code> — 库中定义·未实例化 — [定义:91](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_adc.h#L91>)
- <code>ADC_AnalogWDGConfTypeDef</code> — 库中定义·未实例化 — [定义:119](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_adc.h#L119>)
- <code>ADC_HandleTypeDef</code> — 库中定义·未实例化 — [定义:174](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_adc.h#L174>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_can.h

- <code>CAN_InitTypeDef</code> — 库中定义·未实例化 — [定义:60](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_can.h#L60>)
- <code>CAN_FilterTypeDef</code> — 库中定义·未实例化 — [定义:101](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_can.h#L101>)
- <code>CAN_TxHeaderTypeDef</code> — 库中定义·未实例化 — [定义:155](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_can.h#L155>)
- <code>CAN_RxHeaderTypeDef</code> — 库中定义·未实例化 — [定义:183](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_can.h#L183>)
- <code>CAN_HandleTypeDef</code> — 库中定义·未实例化 — [定义:215](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_can.h#L215>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_cec.h

- <code>CEC_InitTypeDef</code> — 库中定义·未实例化 — [定义:48](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_cec.h#L48>)
- <code>CEC_HandleTypeDef</code> — 库中定义·未实例化 — [定义:122](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_cec.h#L122>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_cortex.h

- <code>MPU_Region_InitTypeDef</code> — 库中定义·未实例化 — [定义:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_cortex.h#L47>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_crc.h

- <code>CRC_HandleTypeDef</code> — 库中定义·未实例化 — [定义:59](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_crc.h#L59>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dac.h

- <code>DAC_HandleTypeDef</code> — 库中定义·未实例化 — [定义:65](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dac.h#L65>)
- <code>DAC_ChannelConfTypeDef</code> — 库中定义·未实例化 — [定义:101](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dac.h#L101>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dma.h

- <code>DMA_InitTypeDef</code> — 实际引用/嵌套 — [定义:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dma.h#L47>)；DMA_HandleTypeDef.Init；本工程无实例
- <code>DMA_HandleTypeDef</code> — 实际引用/嵌套 — [定义:110](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_dma.h#L110>)；潜在 DMA 句柄；本工程无实例

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_eth.h

- <code>ETH_InitTypeDef</code> — 库中定义·未实例化 — [定义:370](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_eth.h#L370>)
- <code>ETH_MACInitTypeDef</code> — 库中定义·未实例化 — [定义:404](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_eth.h#L404>)
- <code>ETH_DMAInitTypeDef</code> — 库中定义·未实例化 — [定义:510](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_eth.h#L510>)
- <code>ETH_DMADescTypeDef</code> — 库中定义·未实例化 — [定义:565](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_eth.h#L565>)
- <code>ETH_DMARxFrameInfos</code> — 库中定义·未实例化 — [定义:580](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_eth.h#L580>)；DMA 接收首尾描述符指针集合
- <code>ETH_HandleTypeDef</code> — 库中定义·未实例化 — [定义:601](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_eth.h#L601>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_exti.h

- <code>EXTI_HandleTypeDef</code> — 库中定义·未实例化 — [定义:56](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_exti.h#L56>)
- <code>EXTI_ConfigTypeDef</code> — 库中定义·未实例化 — [定义:65](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_exti.h#L65>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_flash_ex.h

- <code>FLASH_EraseInitTypeDef</code> — 库中定义·未实例化 — [定义:168](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_flash_ex.h#L168>)
- <code>FLASH_OBProgramInitTypeDef</code> — 库中定义·未实例化 — [定义:188](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_flash_ex.h#L188>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_flash.h

- <code>FLASH_ProcessTypeDef</code> — 库中定义·未实例化 — [定义:86](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_flash.h#L86>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_gpio.h

- <code>GPIO_InitTypeDef</code> — 实际引用/嵌套 — [定义:46](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_gpio.h#L46>)；引脚配置临时对象

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_hcd.h

- <code>HCD_HandleTypeDef</code> — 库中定义·未实例化 — [定义:71](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_hcd.h#L71>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2c.h

- <code>I2C_InitTypeDef</code> — 实际引用/嵌套 — [定义:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2c.h#L47>)；hi2c1/hi2c2.Init
- <code>I2C_HandleTypeDef</code> — 实际引用/嵌套 — [定义:187](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2c.h#L187>)；hi2c1、hi2c2 全局句柄

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2s.h

- <code>I2S_InitTypeDef</code> — 库中定义·未实例化 — [定义:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2s.h#L47>)
- <code>I2S_HandleTypeDef</code> — 库中定义·未实例化 — [定义:88](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_i2s.h#L88>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_irda.h

- <code>IRDA_InitTypeDef</code> — 库中定义·未实例化 — [定义:45](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_irda.h#L45>)
- <code>IRDA_HandleTypeDef</code> — 库中定义·未实例化 — [定义:140](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_irda.h#L140>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_iwdg.h

- <code>IWDG_InitTypeDef</code> — 库中定义·未实例化 — [定义:46](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_iwdg.h#L46>)
- <code>IWDG_HandleTypeDef</code> — 库中定义·未实例化 — [定义:59](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_iwdg.h#L59>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_mmc.h

- <code>HAL_MMC_CardInfoTypeDef</code> — 库中定义·未实例化 — [定义:90](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_mmc.h#L90>)
- <code>MMC_HandleTypeDef</code> — 库中定义·未实例化 — [定义:114](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_mmc.h#L114>)
- <code>HAL_MMC_CardCSDTypeDef</code> — 库中定义·未实例化 — [定义:167](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_mmc.h#L167>)
- <code>HAL_MMC_CardCIDTypeDef</code> — 库中定义·未实例化 — [定义:215](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_mmc.h#L215>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_nand.h

- <code>NAND_IDTypeDef</code> — 库中定义·未实例化 — [定义:60](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_nand.h#L60>)
- <code>NAND_AddressTypeDef</code> — 库中定义·未实例化 — [定义:76](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_nand.h#L76>)
- <code>NAND_DeviceConfigTypeDef</code> — 库中定义·未实例化 — [定义:89](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_nand.h#L89>)
- <code>NAND_HandleTypeDef</code> — 库中定义·未实例化 — [定义:118](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_nand.h#L118>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_nor.h

- <code>NOR_IDTypeDef</code> — 库中定义·未实例化 — [定义:71](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_nor.h#L71>)
- <code>NOR_CFITypeDef</code> — 库中定义·未实例化 — [定义:88](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_nor.h#L88>)
- <code>NOR_HandleTypeDef</code> — 库中定义·未实例化 — [定义:109](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_nor.h#L109>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pccard.h

- <code>PCCARD_HandleTypeDef</code> — 库中定义·未实例化 — [定义:70](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pccard.h#L70>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pcd.h

- <code>PCD_HandleTypeDef</code> — 实际引用/嵌套 — [定义:103](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pcd.h#L103>)；hpcd_USB_FS 底层 USB 句柄

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pwr.h

- <code>PWR_PVDTypeDef</code> — 库中定义·未实例化 — [定义:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_pwr.h#L47>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc_ex.h

- <code>RCC_PLL2InitTypeDef</code> — 仅 F105/F107 条件分支 — [定义:206](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc_ex.h#L206>)
- <code>RCC_OscInitTypeDef</code> — 实际引用/嵌套 — [定义:226](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc_ex.h#L226>)；振荡器/PLL 配置临时对象
- <code>RCC_PLLI2SInitTypeDef</code> — 仅 F105/F107 条件分支 — [定义:265](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc_ex.h#L265>)
- <code>RCC_PeriphCLKInitTypeDef</code> — 库中定义·未实例化 — [定义:281](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc_ex.h#L281>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc.h

- <code>RCC_PLLInitTypeDef</code> — 实际引用/嵌套 — [定义:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc.h#L47>)；内嵌 PLL 配置
- <code>RCC_ClkInitTypeDef</code> — 实际引用/嵌套 — [定义:62](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rcc.h#L62>)；系统/总线时钟配置临时对象

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rtc_ex.h

- <code>RTC_TamperTypeDef</code> — 库中定义·未实例化 — [定义:81](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rtc_ex.h#L81>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rtc.h

- <code>RTC_TimeTypeDef</code> — 库中定义·未实例化 — [定义:92](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rtc.h#L92>)
- <code>RTC_AlarmTypeDef</code> — 库中定义·未实例化 — [定义:108](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rtc.h#L108>)
- <code>RTC_InitTypeDef</code> — 库中定义·未实例化 — [定义:132](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rtc.h#L132>)
- <code>RTC_DateTypeDef</code> — 库中定义·未实例化 — [定义:146](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rtc.h#L146>)
- <code>RTC_HandleTypeDef</code> — 库中定义·未实例化 — [定义:168](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_rtc.h#L168>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_sd.h

- <code>HAL_SD_CardInfoTypeDef</code> — 库中定义·未实例化 — [定义:91](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_sd.h#L91>)
- <code>SD_HandleTypeDef</code> — 库中定义·未实例化 — [定义:117](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_sd.h#L117>)
- <code>HAL_SD_CardCSDTypeDef</code> — 库中定义·未实例化 — [定义:168](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_sd.h#L168>)
- <code>HAL_SD_CardCIDTypeDef</code> — 库中定义·未实例化 — [定义:215](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_sd.h#L215>)
- <code>HAL_SD_CardStatusTypeDef</code> — 库中定义·未实例化 — [定义:236](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_sd.h#L236>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_smartcard.h

- <code>SMARTCARD_InitTypeDef</code> — 库中定义·未实例化 — [定义:46](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_smartcard.h#L46>)
- <code>SMARTCARD_HandleTypeDef</code> — 库中定义·未实例化 — [定义:153](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_smartcard.h#L153>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_spi.h

- <code>SPI_InitTypeDef</code> — 库中定义·未实例化 — [定义:46](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_spi.h#L46>)
- <code>SPI_HandleTypeDef</code> — 库中定义·未实例化 — [定义:104](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_spi.h#L104>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_sram.h

- <code>SRAM_HandleTypeDef</code> — 库中定义·未实例化 — [定义:63](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_sram.h#L63>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim_ex.h

- <code>TIM_HallSensor_InitTypeDef</code> — 库中定义·未实例化 — [定义:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim_ex.h#L47>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h

- <code>TIM_Base_InitTypeDef</code> — 实际引用/嵌套 — [定义:46](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L46>)；htim2/htim3.Init
- <code>TIM_OC_InitTypeDef</code> — 实际引用/嵌套 — [定义:79](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L79>)；PWM 通道配置临时对象
- <code>TIM_OnePulse_InitTypeDef</code> — 库中定义·未实例化 — [定义:111](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L111>)
- <code>TIM_IC_InitTypeDef</code> — 库中定义·未实例化 — [定义:147](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L147>)
- <code>TIM_Encoder_InitTypeDef</code> — 库中定义·未实例化 — [定义:165](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L165>)
- <code>TIM_ClockConfigTypeDef</code> — 实际引用/嵌套 — [定义:198](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L198>)；TIM 时钟源配置临时对象
- <code>TIM_ClearInputConfigTypeDef</code> — 库中定义·未实例化 — [定义:213](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L213>)
- <code>TIM_MasterConfigTypeDef</code> — 实际引用/嵌套 — [定义:231](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L231>)；TIM 主从配置临时对象
- <code>TIM_SlaveConfigTypeDef</code> — 库中定义·未实例化 — [定义:247](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L247>)
- <code>TIM_BreakDeadTimeConfigTypeDef</code> — 库中定义·未实例化 — [定义:267](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L267>)
- <code>TIM_HandleTypeDef</code> — 实际引用/嵌套 — [定义:337](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_tim.h#L337>)；htim2、htim3 全局句柄

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_uart.h

- <code>UART_InitTypeDef</code> — 实际引用/嵌套 — [定义:46](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_uart.h#L46>)；huart1.Init
- <code>UART_HandleTypeDef</code> — 实际引用/嵌套 — [定义:160](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_uart.h#L160>)；huart1 全局句柄

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_usart.h

- <code>USART_InitTypeDef</code> — 库中定义·未实例化 — [定义:46](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_usart.h#L46>)
- <code>USART_HandleTypeDef</code> — 库中定义·未实例化 — [定义:98](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_usart.h#L98>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_wwdg.h

- <code>WWDG_InitTypeDef</code> — 库中定义·未实例化 — [定义:47](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_wwdg.h#L47>)
- <code>WWDG_HandleTypeDef</code> — 库中定义·未实例化 — [定义:69](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_wwdg.h#L69>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_adc.h

- <code>LL_ADC_CommonInitTypeDef</code> — 库中定义·未实例化 — [定义:251](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_adc.h#L251>)
- <code>LL_ADC_InitTypeDef</code> — 库中定义·未实例化 — [定义:278](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_adc.h#L278>)
- <code>LL_ADC_REG_InitTypeDef</code> — 库中定义·未实例化 — [定义:311](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_adc.h#L311>)
- <code>LL_ADC_INJ_InitTypeDef</code> — 库中定义·未实例化 — [定义:365](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_adc.h#L365>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_dac.h

- <code>LL_DAC_InitTypeDef</code> — 库中定义·未实例化 — [定义:155](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_dac.h#L155>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_dma.h

- <code>LL_DMA_InitTypeDef</code> — 库中定义·未实例化 — [定义:75](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_dma.h#L75>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_exti.h

- <code>LL_EXTI_InitTypeDef</code> — 库中定义·未实例化 — [定义:57](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_exti.h#L57>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_fsmc.h

- <code>FSMC_NORSRAM_InitTypeDef</code> — 库中定义·未实例化 — [定义:161](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_fsmc.h#L161>)
- <code>FSMC_NORSRAM_TimingTypeDef</code> — 库中定义·未实例化 — [定义:220](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_fsmc.h#L220>)
- <code>FSMC_NAND_InitTypeDef</code> — 库中定义·未实例化 — [定义:266](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_fsmc.h#L266>)
- <code>FSMC_NAND_PCC_TimingTypeDef</code> — 库中定义·未实例化 — [定义:297](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_fsmc.h#L297>)
- <code>FSMC_PCCARD_InitTypeDef</code> — 库中定义·未实例化 — [定义:330](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_fsmc.h#L330>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_gpio.h

- <code>LL_GPIO_InitTypeDef</code> — 库中定义·未实例化 — [定义:74](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_gpio.h#L74>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_i2c.h

- <code>LL_I2C_InitTypeDef</code> — 库中定义·未实例化 — [定义:70](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_i2c.h#L70>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_rcc.h

- <code>LL_RCC_ClocksTypeDef</code> — 库中定义·未实例化 — [定义:64](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_rcc.h#L64>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_rtc.h

- <code>LL_RTC_InitTypeDef</code> — 库中定义·未实例化 — [定义:63](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_rtc.h#L63>)
- <code>LL_RTC_TimeTypeDef</code> — 库中定义·未实例化 — [定义:82](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_rtc.h#L82>)
- <code>LL_RTC_AlarmTypeDef</code> — 库中定义·未实例化 — [定义:98](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_rtc.h#L98>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_sdmmc.h

- <code>SDIO_InitTypeDef</code> — 库中定义·未实例化 — [定义:48](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_sdmmc.h#L48>)
- <code>SDIO_CmdInitTypeDef</code> — 库中定义·未实例化 — [定义:76](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_sdmmc.h#L76>)
- <code>SDIO_DataInitTypeDef</code> — 库中定义·未实例化 — [定义:102](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_sdmmc.h#L102>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_spi.h

- <code>LL_SPI_InitTypeDef</code> — 库中定义·未实例化 — [定义:53](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_spi.h#L53>)
- <code>LL_I2S_InitTypeDef</code> — 库中定义·未实例化 — [定义:1138](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_spi.h#L1138>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_tim.h

- <code>LL_TIM_InitTypeDef</code> — 库中定义·未实例化 — [定义:176](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_tim.h#L176>)
- <code>LL_TIM_OC_InitTypeDef</code> — 库中定义·未实例化 — [定义:223](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_tim.h#L223>)
- <code>LL_TIM_IC_InitTypeDef</code> — 库中定义·未实例化 — [定义:279](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_tim.h#L279>)
- <code>LL_TIM_ENCODER_InitTypeDef</code> — 库中定义·未实例化 — [定义:311](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_tim.h#L311>)
- <code>LL_TIM_HALLSENSOR_InitTypeDef</code> — 库中定义·未实例化 — [定义:372](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_tim.h#L372>)
- <code>LL_TIM_BDTR_InitTypeDef</code> — 库中定义·未实例化 — [定义:408](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_tim.h#L408>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usart.h

- <code>LL_USART_InitTypeDef</code> — 库中定义·未实例化 — [定义:73](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usart.h#L73>)
- <code>LL_USART_ClockInitTypeDef</code> — 库中定义·未实例化 — [定义:114](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usart.h#L114>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usb.h

- <code>USB_CfgTypeDef</code> — 实际引用/嵌套 — [定义:93](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usb.h#L93>)；PCD_InitTypeDef 的实际底层配置
- <code>USB_EPTypeDef</code> — 实际引用/嵌套 — [定义:134](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usb.h#L134>)；PCD_EPTypeDef 的实际底层端点对象
- <code>USB_HCTypeDef</code> — 库中定义·未实例化 — [定义:198](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_usb.h#L198>)

### Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_utils.h

- <code>LL_UTILS_PLLInitTypeDef</code> — 库中定义·未实例化 — [定义:90](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_utils.h#L90>)
- <code>LL_UTILS_ClkInitTypeDef</code> — 库中定义·未实例化 — [定义:108](<../Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_ll_utils.h#L108>)

### Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc/usbd_cdc.h

- <code>USBD_CDC_LineCodingTypeDef</code> — 库中定义·未实例化 — [定义:93](<../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc/usbd_cdc.h#L93>)
- <code>USBD_CDC_ItfTypeDef</code> — 实际引用/嵌套 — [定义:101](<../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc/usbd_cdc.h#L101>)；USBD_Interface_fops_FS 应用回调表
- <code>USBD_CDC_HandleTypeDef</code> — 实际引用/嵌套 — [定义:111](<../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc/usbd_cdc.h#L111>)；pClassData 指向的 CDC 运行对象

### Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h

- <code>USBD_SetupReqTypedef</code> — 实际引用/嵌套 — [定义:159](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L159>)；hUsbDeviceFS.request 内嵌控制请求
- <code>USBD_ClassTypeDef</code> — 实际引用/嵌套 — [定义:170](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L170>)；USBD_CDC 类回调表
- <code>USBD_DescriptorsTypeDef</code> — 实际引用/嵌套 — [定义:212](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L212>)；FS_Desc 描述符 getter 表
- <code>USBD_EndpointTypeDef</code> — 实际引用/嵌套 — [定义:227](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L227>)；hUsbDeviceFS.ep_in/out 内嵌端点状态
- <code>USBD_HandleTypeDef</code> — 实际引用/嵌套 — [定义:237](<../Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h#L237>)；hUsbDeviceFS 协议栈总句柄

### tests/pid_loop_sim.c

- <code>plant_t</code> — 测试专用 — [定义:56](<../tests/pid_loop_sim.c#L56>)；PC PID 仿真被控对象

## 5. 阅读这份索引时的注意事项

1. **同名多条不等于重复错误。** ST 头文件为不同芯片/外设版本保留条件分支；本工程只走 F103 + HAL + USB FS 的那一支。
2. **“有定义”不等于“有对象”。** 例如 HAL 定义了 <code>CAN_HandleTypeDef</code>、<code>ETH_HandleTypeDef</code>、<code>DMA_HandleTypeDef</code>，但当前工程没有创建 CAN/ETH/DMA 实例。
3. **“有指针字段”不等于“字段非空”。** I²C/TIM/UART handle 里的 DMA 指针当前都是 NULL。
4. **寄存器结构不是 RAM 对象。** <code>I2C_TypeDef</code>/<code>TIM_TypeDef</code>/<code>USB_TypeDef</code> 等是固定地址的寄存器布局；HAL handle 的 <code>Instance</code> 指向它们。
5. **回调开关会影响布局。** 本工程 I²C/TIM/UART/PCD 的 HAL register callback 开关都是 0，所以那些可选回调函数指针成员没有编译进来；USB 协议栈自身的回调表是另一套机制。
6. **条件变体不要混用。** <code>RCC_PLL2InitTypeDef</code>、<code>RCC_PLLI2SInitTypeDef</code> 只属于 F105/F107 分支；F103C8 的 <code>RCC_OscInitTypeDef</code> 没有 PLL2 成员。
