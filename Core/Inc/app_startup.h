/**
 * @file    app_startup.h
 * @brief   启动流程：PB0 上电模式选择、正常自检、CDC 文本诊断
 *
 * 正常模式与逃课模式共用同一份横幅和传感器自检，避免两套逻辑逐渐走偏。
 * 换启动流程/传感器组合时改 app_startup.c；换通信方式时改 app_log.c。
 */
#ifndef APP_STARTUP_H
#define APP_STARTUP_H

#ifdef __cplusplus
extern "C" {
#endif

/** 正常启动：立即执行完整自检，文本只走 USART1，CDC 留给二进制协议。 */
void app_startup_run(void);

/** 按住 PB0 上电时调用：等 USB 枚举后只输出 CDC 文本，不启动 PWM/协议。 */
void app_startup_debug(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_STARTUP_H */
