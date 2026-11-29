/**
 * @file    app.c
 * @brief   应用编排：选择启动模式、维护 T0 按键/LED、轮询二进制协议
 *
 * 这里只保留“顺序”；文本发送在 app_log.c，启动自检在 app_startup.c。
 * main.c 仍然只负责 CubeMX 硬件初始化，然后调用 app_init()/app_poll()。
 */
#include "main.h"
#include "app.h"
#include "app_cfg.h"
#include "app_startup.h"
#include "proto_app.h"

#include <stdio.h>

/* ---------------- 20ms 消抖按键：返回 1 = 刚按下 ---------------- */
static uint8_t key_scan(void)
{
  static uint8_t  stable   = 0;   /* 稳定态 0=松开 1=按下 */
  static uint8_t  raw_prev = 0;
  static uint32_t t_edge   = 0;

  /* ★ PB0 外接按键：**按下接 3V3**，10k 下拉（CubeMX 里 KEY 也配成
   *   GPIO_PULLDOWN 兜底），所以"按下"读到的是 GPIO_PIN_SET。
   *   如果换成接地按键 + 内部上拉，这一行必须翻成 GPIO_PIN_RESET，
   *   否则按键逻辑整个反掉。线没插好时引脚被下拉，稳定读"松开"。 */
  uint8_t  raw = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_SET) ? 1u : 0u;
  uint32_t now = HAL_GetTick();

  if (raw != raw_prev)          /* 电平刚变，重新计时 */
  {
    raw_prev = raw;
    t_edge   = now;
    return 0;
  }

  if ((raw != stable) && ((now - t_edge) >= APP_KEY_DEBOUNCE_MS))
  {
    stable = raw;               /* 稳定了才认 */
    if (stable)
    {
      return 1u;                /* 只在按下沿给一次事件 */
    }
  }
  return 0;
}

/* ---------------- T0 主循环体 ---------------- */
static void t0_loop(void)
{
  static uint8_t  led_on  = 0;   /* 逻辑亮灭；PC13=LED，低电平点亮 */
  static uint32_t t_blink = 0;

  /* T0 原文：「LED 以 1Hz 闪烁，按键能翻转 LED 状态」。
   * 1Hz = 每 500ms 翻转一次；按键翻转叠加在闪烁之上并重置计时，
   * 按下的瞬间一定看得到变化，不会被下一拍闪回去。 */
  if ((HAL_GetTick() - t_blink) >= 500u)
  {
    t_blink = HAL_GetTick();
    led_on  = (uint8_t)!led_on;
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, led_on ? GPIO_PIN_RESET : GPIO_PIN_SET);
  }

  if (key_scan())
  {
    led_on  = (uint8_t)!led_on;
    t_blink = HAL_GetTick();      /* 重置闪烁相位，按下后至少亮/灭满 500ms */
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, led_on ? GPIO_PIN_RESET : GPIO_PIN_SET);
    /* 脚名跟 main.h 的 KEY_GPIO_Port / KEY_Pin 走。
     * 换板改引脚时，这行字符串里的 "PB0" 也要跟着改，不然日志会骗人。 */
    printf("[T0] PB0 按下 -> LED %s\r\n", led_on ? "ON" : "OFF");
  }
}

/* ==========================================================================
 * 应用层唯一入口：main.c 只调用这两个函数
 * ========================================================================== */
void app_init(void)
{
  /* 上电时 PB0 高：进入 CDC 文本诊断；USB 5 s 未枚举则返回正常启动。 */
  if (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_SET)
  {
    app_startup_debug();
  }

  /* 正常模式立即自检并启动 PWM；文本只走 USART1，CDC 留给二进制协议。 */
  app_startup_run();
  proto_app_init();          /* 先 arm_init，再初始化协议，顺序不能反 */
}

void app_poll(void)
{
  t0_loop();
  proto_app_poll();          /* 收支协议帧、按 50Hz 上报状态、1Hz 心跳 */
}
