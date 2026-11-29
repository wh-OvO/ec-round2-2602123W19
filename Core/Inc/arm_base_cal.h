#ifndef ARM_BASE_CAL_H
#define ARM_BASE_CAL_H

#ifdef __cplusplus
extern "C" {
#endif

/* AS5600 原始磁角度（度）→ J1 机械角（度）。 */
float arm_base_raw_to_deg(float raw_deg);

#ifdef __cplusplus
}
#endif

#endif /* ARM_BASE_CAL_H */
