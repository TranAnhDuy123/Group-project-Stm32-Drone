/**
 * @file    pid.h
 * @brief   Cascade Double Loop PID Controller for Quadcopter
 * 
 * Based on M-HIVE STM32 Drone Course architecture
 * 
 * ARCHITECTURE:
 * =============
 * OUTER LOOP: Angle Control (P + I + D_gyro)
 * INNER LOOP: Rate Control  (P + I + D_accel)
 */

#ifndef __PID_H__
#define __PID_H__

#include <stdint.h>

/* ======================== CONFIGURATION ======================== */

// PID loop frequency
#define PID_FREQ            250
#define PID_DT              (1.0f / PID_FREQ)   // 0.004s at 250Hz

// Anti-windup limits for integral terms
#define ERR_SUM_MAX         500.0f
#define OUT_ERR_SUM_MAX     500.0f    // Outer loop I limit
#define IN_ERR_SUM_MAX      500.0f    // Inner loop I limit

/* ======================== DATA STRUCTURES ======================== */

// Euler angles structure
typedef struct {
    float roll;
    float pitch;
    float yaw;
} euler_t;

// PID Loop structure (used for both Inner and Outer loops)
typedef struct {
    // Gains
    float kp;
    float ki;
    float kd;
    
    // Inputs
    float reference;      // Setpoint
    float meas_value;     // Measured Value
    
    // Internal State
    float error;          // Current error
    float error_sum;      // Integral of error
    float error_deriv;    // Derivative of error
    float error_deriv_filt; // Filtered derivative
    float meas_value_prev; // Previous measured value (for derivative)

    // Outputs parts (for debugging)
    float p_result;
    float i_result;
    float d_result;
    
    float pid_result;     // Final output
} pid_loop_t;

// Double PID structure (Outer = Angle, Inner = Rate)
typedef struct {
    pid_loop_t out; // Outer loop (Angle Control)
    pid_loop_t in;  // Inner loop (Rate Control)
} pid_double_t;

// Complete flight controller
typedef struct {
    pid_double_t roll;
    pid_double_t pitch;
    pid_loop_t   yaw;   // Yaw is typically Rate control only (Single Loop)
    
    // Motor outputs (CCR ticks)
    uint16_t motor_fl;  // Front-Left
    uint16_t motor_fr;  // Front-Right
    uint16_t motor_bl;  // Back-Left
    uint16_t motor_br;  // Back-Right
} flight_controller_t;

/* ======================== FUNCTIONS ======================== */

/**
 * @brief  Initialize flight controller with Single Loop gains
 */
void FlightController_Init(flight_controller_t *fc);

/**
 * @brief  Reset all integrators
 */
void FlightController_Reset(flight_controller_t *fc);

/**
 * @brief  Update flight controller (call at 250Hz)
 * @param  fc: Flight controller struct
 * @param  euler: Current Euler angles from IMU (Angle)
 * @param  gyro_roll: Roll rate from gyro (Rate)
 * @param  gyro_pitch: Pitch rate from gyro (Rate)
 * @param  gyro_yaw: Yaw rate from gyro (Rate)
 * @param  ibus_throttle: Raw iBus throttle (1000-2000)
 * @param  target_roll: Target roll angle (deg)
 * @param  target_pitch: Target pitch angle (deg)
 * @param  target_yaw_rate: Target yaw rate (deg/s)
 */
void FlightController_Update(flight_controller_t *fc,
                             const euler_t *euler,
                             float gyro_roll, float gyro_pitch, float gyro_yaw,
                             uint16_t ibus_throttle,
                             float target_roll, float target_pitch, float target_yaw_rate);

#endif /* __PID_H__ */