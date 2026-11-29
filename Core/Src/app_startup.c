/**
 * @file    app_startup.c
 * @brief   启动模式、完整自检与 PB0 文本诊断
 *
 * 正常：PB0 低电平 -> 立即初始化舵机/传感器 -> USART1 自检 -> 二进制协议。
 * 逃课：PB0 高电平 -> 等 USB 枚举 -> CDC 文本自检 -> 持续输出状态。
 * 正常模式的 CDC 始终只跑二进制协议；文本诊断只在逃课模式使用。
 */
#include "main.h"
#include "app_cfg.h"
#include "app_log.h"
#include "app_startup.h"

#include <stdio.h>
#include "arm_pwm.h"
#include "arm_joint.h"
#include "arm_cfg.h"
#include "as5600.h"
#include "mpu6050.h"
#include "usbd_cdc_if.h"

/* CubeMX 把 USB 句柄定义在 usb_device.c；启动模块只读枚举状态。 */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* ---------------- 逃课模式只等 USB 枚举，最多 5 s ---------------- */
static uint8_t wait_for_usb_configured(void)
{
  uint32_t t0 = HAL_GetTick();

  while ((HAL_GetTick() - t0) < 5000u)
  {
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED)
    {
      return 1u;
    }
    HAL_Delay(10u);
  }
  return 0u;
}

/* ---------------- 复位原因与完整自检横幅 ---------------- */
static const char *reset_cause_str(void)
{
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)  != RESET) { return "POR/PDR 上电复位"; }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)  != RESET) { return "NRST 外部复位脚"; }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)  != RESET) { return "SW 软件复位"; }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET) { return "IWDG 独立看门狗"; }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST) != RESET) { return "WWDG 窗口看门狗"; }
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST) != RESET) { return "LPWR 低功耗复位"; }
  return "未识别";
}

static const char *s_reset_cause;

static void print_banner(uint8_t pwm_started)
{
  uint8_t j;

  if (s_reset_cause == NULL) { s_reset_cause = reset_cause_str(); }

  printf("\r\n==============================\r\n");
  printf(" 工程名 : %s  v%s\r\n", APP_FW_NAME, APP_FW_VERSION);
  printf(" 芯片   : STM32F103C8T6 (64K Flash / 20K RAM)\r\n");
  printf(" SYSCLK : %lu Hz\r\n", (unsigned long)HAL_RCC_GetSysClockFreq());
  printf(" HCLK   : %lu Hz\r\n", (unsigned long)HAL_RCC_GetHCLKFreq());
  printf(" PCLK1  : %lu Hz\r\n", (unsigned long)HAL_RCC_GetPCLK1Freq());
  printf(" PCLK2  : %lu Hz\r\n", (unsigned long)HAL_RCC_GetPCLK2Freq());
  printf(" USB    : 48 MHz\r\n");
  printf(" 复位源 : %s\r\n", s_reset_cause);
  printf(" PWM    : TIM2 4ch @ 50Hz, tick=%u Hz, CCR=%u~%u (中位 %u)\r\n",
         (unsigned)ARM_PWM_TICK_HZ,
         (unsigned)ARM_PWM_US_TO_CCR(SERVO_US_NOMINAL_MIN),
         (unsigned)ARM_PWM_US_TO_CCR(SERVO_US_NOMINAL_MAX),
         (unsigned)ARM_PWM_US_TO_CCR(SERVO_US_HOME));

  printf(" 关节标定表 (改 Core/Src/arm_cfg.c):\r\n");
  for (j = 0u; j < ARM_JOINT_NUM; j++)
  {
    printf("   [%u] %s  %d~%d deg  home %d  %u~%u us\r\n",
           (unsigned)j, g_arm_joint[j].name,
           (int)g_arm_joint[j].deg_min, (int)g_arm_joint[j].deg_max,
           (int)g_arm_joint[j].deg_home,
           (unsigned)g_arm_joint[j].us_at_deg_min,
           (unsigned)g_arm_joint[j].us_at_deg_max);
  }
  printf("==============================\r\n");

  if (pwm_started != 0u)
  {
    printf("[T1] 就绪: 四路 PWM 已输出中位；标定见 docs/T1_角度脉宽映射_说明.md\r\n");
  }
  else
  {
    printf("[T1] 逃课模式: 四路 PWM 未启动；以上仅为配置，不输出舵机脉宽。\r\n");
  }

  if (mpu6050_present() != 0u)
  {
    printf("[T4] MPU6050 在线 (±2g/±500dps, 50Hz, I2C1 %ukHz)\r\n",
           (unsigned)(ARM_I2C1_CLOCK_HZ / 1000u));
  }
  else
  {
    printf("[T4] MPU6050 未检测到（pitch 填 0，其余功能照常；见 docs/T4_MPU6050_说明.md）\r\n");
  }
}

/* 正常/逃课唯一区别就是是否启动舵机；传感器和横幅完全复用。 */
static void run_selftest(uint8_t pwm_started)
{
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  if (pwm_started != 0u)
  {
    arm_init();
    arm_joint_init();  /* 内部探测 AS5600，并据结果设置底座故障位。 */
  }
  else
  {
    (void)as5600_init();
  }
  (void)mpu6050_init();
  print_banner(pwm_started);
}

/* ---------------- 正常启动 ---------------- */
void app_startup_run(void)
{
  /* 正常模式不等串口助手：先完成自检并启动 PWM，随后立即进入协议。 */
  app_log_enable(APP_LOG_USART);
  run_selftest(1u);
  printf("[T0] 自检完成；USB CDC 保持二进制协议。\r\n");
  __HAL_RCC_CLEAR_RESET_FLAGS();
}

/* ---------------- 无 USB-TTL 时的文本诊断模式 ---------------- */
void app_startup_debug(void)
{
  /* 按住 PB0 上电：最多等 USB 枚举 5 s；未枚举则返回，照常启动正常模式。 */
  if (wait_for_usb_configured() == 0u)
  {
    return;
  }

  app_log_enable(APP_LOG_CDC);
  printf("\r\n[USB-LOG] FULL SELFTEST over USB CDC (hold PB0 during reset)\r\n"
         "Open the USB Serial Device COM port, UTF-8, any baud rate.\r\n"
         "PWM outputs are NOT started in this debug mode.\r\n"
         "Release the key and reset -> back to binary protocol.\r\n");

  run_selftest(0u);
  while (1)
  {
    printf("[%8lu ms] LED=%s  MPU6050=%s\r\n",
           (unsigned long)HAL_GetTick(),
           (HAL_GPIO_ReadPin(LED_GPIO_Port, LED_Pin) == GPIO_PIN_RESET) ? "ON " : "OFF",
           (mpu6050_present() != 0u) ? "yes" : "no");
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    HAL_Delay(500u);
  }
}
