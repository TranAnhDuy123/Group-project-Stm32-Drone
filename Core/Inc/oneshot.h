/**
 ******************************************************************************
 * @file    oneshot.h
 * @brief   OneShot125 ESC Protocol for STM32F401
 * 
 * Direct PWM implementation with calibrated tick values
 ******************************************************************************
 */

#ifndef __ONESHOT_H__
#define __ONESHOT_H__

#include "main.h"

/* OneShot125 tick values (calibrated for actual HSI frequency ~82.35MHz) */
#define ONESHOT_MIN_TICKS     10294   // ~125µs
#define ONESHOT_MAX_TICKS     20595   // ~250µs

void OneShot_Init(TIM_HandleTypeDef *htim);
void OneShot_SetThrottle(uint8_t motor1, uint8_t motor2, uint8_t motor3, uint8_t motor4);
void OneShot_WriteTicks(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4);
void OneShot_Stop(void);
void OneShot_Arm(void);
void OneShot_CalibrateESC(void);

#endif /* __ONESHOT_H__ */
