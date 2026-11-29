/**
 * @file    app_log.h
 * @brief   启动/诊断阶段的文本日志：只负责“文字往哪里送”
 *
 * 正常启动只使能 USART1，PB0 逃课模式只使能 CDC；两者不会同时占用 CDC。
 * 换板时只需替换本模块的 UART/USB 实现。
 */
#ifndef APP_LOG_H
#define APP_LOG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define APP_LOG_USART  0x01u
#define APP_LOG_CDC    0x02u

/** 打开文本日志；targets 可取 APP_LOG_USART / APP_LOG_CDC 的位或。 */
void app_log_enable(uint8_t targets);

#ifdef __cplusplus
}
#endif

#endif /* APP_LOG_H */
