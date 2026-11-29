/**
 * @file    app_log.c
 * @brief   文本日志路由与 CDC 稳定发送
 *
 * 这里不关心自检内容，也不关心协议内容；正常启动只走 USART1，PB0 逃课
 * 模式只走 CDC。CDC_Transmit_FS() 是异步的，所以文本使用独立稳定缓冲，
 * 并有限等待 TxState，避免复用 printf 的行缓冲或长时间卡住诊断模式。
 */
#include "main.h"
#include "app_log.h"
#include "usbd_cdc_if.h"

#include <stdio.h>
#include <string.h>

/* CubeMX 把句柄分别定义在 main.c / usb_device.c，但没有统一公开声明。 */
extern UART_HandleTypeDef huart1;
extern USBD_HandleTypeDef hUsbDeviceFS;

#define LOG_BUF_SIZE      160u
#define CDC_TEXT_BUF_SIZE 256u
#define CDC_TEXT_WAIT_MS  20u

static char     s_log_buf[LOG_BUF_SIZE];
static char     s_cdc_text_buf[CDC_TEXT_BUF_SIZE];
static uint16_t s_log_len;
static uint8_t  s_log_mask;

static void cdc_write_text(const char *s, int n)
{
  USBD_CDC_HandleTypeDef *hcdc;
  uint32_t t0;

  if ((n <= 0) || (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) ||
      (hUsbDeviceFS.pClassData == NULL))
  {
    return;
  }
  if (n > (int)CDC_TEXT_BUF_SIZE)
  {
    n = (int)CDC_TEXT_BUF_SIZE;
  }

  hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  t0 = HAL_GetTick();
  while ((hcdc->TxState != 0u) && ((HAL_GetTick() - t0) < CDC_TEXT_WAIT_MS))
  {
    HAL_Delay(1u);
  }
  if (hcdc->TxState != 0u)
  {
    return;  /* 主机没在读：丢掉这一行，不拖死逃课模式。 */
  }

  memcpy(s_cdc_text_buf, s, (size_t)n);
  if (CDC_Transmit_FS((uint8_t *)s_cdc_text_buf, (uint16_t)n) != USBD_OK)
  {
    return;
  }

  /* 文本缓冲必须等本次发送结束才能复用；最多等 20 ms。 */
  t0 = HAL_GetTick();
  while ((hcdc->TxState != 0u) && ((HAL_GetTick() - t0) < CDC_TEXT_WAIT_MS))
  {
    HAL_Delay(1u);
  }
}

static void log_flush(void)
{
  if (s_log_len == 0u) { return; }

  if ((s_log_mask & APP_LOG_USART) != 0u)
  {
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)s_log_buf, s_log_len, 50u);
  }
  if ((s_log_mask & APP_LOG_CDC) != 0u)
  {
    cdc_write_text(s_log_buf, (int)s_log_len);
  }
  s_log_len = 0u;
}

/* newlib：printf() -> _write() -> __io_putchar()。 */
int __io_putchar(int ch)
{
  if (s_log_mask == 0u) { return ch; }

  if (s_log_len >= (LOG_BUF_SIZE - 1u)) { log_flush(); }
  s_log_buf[s_log_len++] = (char)ch;
  if (ch == '\n') { log_flush(); }
  return ch;
}

void app_log_enable(uint8_t targets)
{
  (void)setvbuf(stdout, NULL, _IONBF, 0);
  s_log_mask = targets;
}
