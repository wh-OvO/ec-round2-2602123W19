/**
 * @file    app.h
 * @brief   应用层对外接口：main.c 只负责初始化和轮询
 */
#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

/** 上电应用初始化；PB0 逃课模式会在此函数内持续运行，不返回。 */
void app_init(void);

/** 主循环每轮调用一次：按键/LED 维护 + 二进制协议轮询。 */
void app_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_H */
