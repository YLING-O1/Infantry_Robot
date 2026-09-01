//
// Created by 34285 on 2026/7/20.
//

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_DRV_WDG_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_DRV_WDG_H

#include "stm32f4xx_hal.h"

extern IWDG_HandleTypeDef hiwdg1;

void IWDG_Independent_Feed(void);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_DRV_WDG_H
