/**
 ******************************************************************************
 * @file    oneshot.c
 * @brief   OneShot125 - Simple and Direct
 * 
 * STM32F401 @ 84MHz, TIM1 PSC=0, ARR=41999 (500µs period = 2kHz)
 * OneShot125: 125µs (0%) to 250µs (100%)
 * 
 * Ticks @ 84MHz:
 *   125µs = 10500 ticks (MIN / motors off)
 *   250µs = 21000 ticks (MAX / full throttle)
 ******************************************************************************
 */

#include "oneshot.h"

// Compile-time constants for 82.35MHz timer clock
#define TICKS_MIN   11323u   // 125µs 10294u (do not delete)
#define TICKS_MAX   20588u   // 250µs

static TIM_HandleTypeDef *htim;

void OneShot_Init(TIM_HandleTypeDef *timer) {
    htim = timer;
    
    // Set all to minimum before starting
//    htim->Instance->CCR1 = TICKS_MIN;
//    htim->Instance->CCR2 = TICKS_MIN;
//    htim->Instance->CCR3 = TICKS_MIN;
//    htim->Instance->CCR4 = TICKS_MIN;
    
    // Start PWM on all 4 channels
    HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(htim, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(htim, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(htim, TIM_CHANNEL_4);
    
    // TIM1 is advanced timer - enable main output
    __HAL_TIM_MOE_ENABLE(htim);
}

void OneShot_WriteTicks(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4) {
    // Direct register write - caller must ensure valid range [10500, 21000]
    htim->Instance->CCR1 = m1;
    htim->Instance->CCR2 = m2;
    htim->Instance->CCR3 = m3;
    htim->Instance->CCR4 = m4;
}

void OneShot_SetThrottle(uint8_t motor1, uint8_t motor2, uint8_t motor3, uint8_t motor4) {
    // 0-100% -> 10500-21000 ticks (span=10500, so percent*105)
    htim->Instance->CCR1 = TICKS_MIN + ((uint32_t)motor1 * 105u);
    htim->Instance->CCR2 = TICKS_MIN + ((uint32_t)motor2 * 105u);
    htim->Instance->CCR3 = TICKS_MIN + ((uint32_t)motor3 * 105u);
    htim->Instance->CCR4 = TICKS_MIN + ((uint32_t)motor4 * 105u);
}

void OneShot_Stop(void) {
    htim->Instance->CCR1 = 10294;
    htim->Instance->CCR2 = 10294;
    htim->Instance->CCR3 = 10294;
    htim->Instance->CCR4 = 10294;
}

void OneShot_Arm(void) {
    OneShot_Stop();
    HAL_Delay(2000);
}

void OneShot_CalibrateESC(void) {
    // Send MAX for 7s (connect battery during this)
    htim->Instance->CCR1 = TICKS_MAX;
    htim->Instance->CCR2 = TICKS_MAX;
    htim->Instance->CCR3 = TICKS_MAX;
    htim->Instance->CCR4 = TICKS_MAX;
    HAL_Delay(7000);
    htim->Instance->CCR1 = 10294;
    htim->Instance->CCR2 = 10294;
    htim->Instance->CCR3 = 10294;
    htim->Instance->CCR4 = 10294;
    // Send MIN for 8s (ESC saves calibration)
    HAL_Delay(8000);
    OneShot_Stop();

}
