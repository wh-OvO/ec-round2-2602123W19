/**
 * @file    app_cfg.h
 * @brief   应用层常量：固件标识、按键消抖与两路 I²C 速率
 *
 * 舵机的角度/脉宽/时基参数仍只允许出现在 arm_cfg.h。
 */
#ifndef APP_CFG_H
#define APP_CFG_H

#define APP_FW_NAME          "rm_arm"
#define APP_FW_VERSION       "0.2.0"
#define APP_KEY_DEBOUNCE_MS  20u

/* 长杜邦线阶段先用 Standard Mode 求稳定；线短、上拉规范后可改回 400000u 复测。
 * I²C1 只接 MPU6050（PB6/PB7），I²C2 只接 AS5600（PB10/PB11），物理隔离。 */
#define ARM_I2C1_CLOCK_HZ   100000u
#define ARM_I2C2_CLOCK_HZ   ARM_I2C1_CLOCK_HZ

#endif /* APP_CFG_H */
