/**
 * @file    pid.c
 * @brief   Cascade Double Loop PID Controller
 * 
 * ARCHITECTURE (Cascade/Double Loop):
 * ===================================
 * Based on M-HIVE STM32 Drone Course by ChrisP (Wonyeob Park)
 * 
 * OUTER LOOP (Angle Control):
 *   Input: Target Angle, Current Angle
 *   D-term: Uses -gyro_rate directly (gyro = derivative of angle)
 *   Output: Desired angular rate (deg/s) -> feeds Inner Loop
 * 
 * INNER LOOP (Rate Control):
 *   Input: Desired Rate (from outer), Current Rate (gyro)
 *   D-term: Uses -(rate - rate_prev) / DT = angular acceleration
 *   Output: Motor correction value
 * 
 * References:
 * - https://www.servotecnica.com/en/resources/white-papers-en-mobile/dual-loop-advanced-control-techniques-for-real-world-drivetrains/
 * - https://controlguru.com/the-cascade-control-architecture/
 */

#include "pid.h"

/* ======================== HELPER ======================== */

static inline float constrain(float val, float min, float max) {
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

#define OUTER_DERIV_FILT_ENABLE 1
#define INNER_DERIV_FILT_ENABLE 1

/* ======================== DOUBLE PID CALCULATION ======================== */

/**
 * @brief  Double Loop PID Calculation (Angle -> Rate)
 * @param  axis: Double PID structure (contains out and in loops)
 * @param  set_point_angle: Target Angle (deg)
 * @param  angle: Current Angle (deg) - from quaternion/AHRS
 * @param  rate: Current Angular Rate (deg/s) - from gyro
 */
void Double_Roll_Pitch_PID_Calculation(pid_double_t* axis, float set_point_angle, float angle, float rate)
{
	/*********** OUTER LOOP: Angular Position Control *************/
	axis->out.reference = set_point_angle;
	axis->out.meas_value = angle;

	// P term
	axis->out.error = axis->out.reference - axis->out.meas_value;
	axis->out.p_result = axis->out.error * axis->out.kp;

	// I term with anti-windup
	axis->out.error_sum = axis->out.error_sum + axis->out.error * PID_DT;
	axis->out.error_sum = constrain(axis->out.error_sum, -OUT_ERR_SUM_MAX, OUT_ERR_SUM_MAX);
	axis->out.i_result = axis->out.error_sum * axis->out.ki;

	// D term: Use -rate directly (gyro IS the derivative of angle)
	axis->out.error_deriv = -rate;

#if !OUTER_DERIV_FILT_ENABLE
	axis->out.d_result = axis->out.error_deriv * axis->out.kd;
#else
	// Low-pass filter: 0.4/0.6 as in M-HIVE reference
	axis->out.error_deriv_filt = axis->out.error_deriv_filt * 0.5f + axis->out.error_deriv * 0.5f;
	axis->out.d_result = axis->out.error_deriv_filt * axis->out.kd;
#endif

	// Outer loop output = desired angular rate for inner loop
	axis->out.pid_result = axis->out.p_result + axis->out.i_result + axis->out.d_result;
	/****************************************************************/
	
	/*********** INNER LOOP: Angular Rate Control *************/
	axis->in.reference = axis->out.pid_result;  // Setpoint from outer loop
	axis->in.meas_value = rate;                 // Current gyro rate

	// P term
	axis->in.error = axis->in.reference - axis->in.meas_value;
	axis->in.p_result = axis->in.error * axis->in.kp;

	// I term with anti-windup (NOTE: M-HIVE has a bug here, we fix it)
	axis->in.error_sum = axis->in.error_sum + axis->in.error * PID_DT;
	axis->in.error_sum = constrain(axis->in.error_sum, -IN_ERR_SUM_MAX, IN_ERR_SUM_MAX);
	axis->in.i_result = axis->in.error_sum * axis->in.ki;

	// D term: derivative of rate = angular acceleration
	// MUST divide by DT to get proper units (deg/s²)
	// This is mathematically correct - Kd must be SMALL to compensate
	axis->in.error_deriv = -(axis->in.meas_value - axis->in.meas_value_prev) / PID_DT;
	axis->in.meas_value_prev = axis->in.meas_value;

#if !INNER_DERIV_FILT_ENABLE
	axis->in.d_result = axis->in.error_deriv * axis->in.kd;
#else
	// Low-pass filter: 0.5/0.5 as in M-HIVE reference (can increase to 0.7/0.3 if noisy)
	axis->in.error_deriv_filt = axis->in.error_deriv_filt * 0.6f + axis->in.error_deriv * 0.4f;
	axis->in.d_result = axis->in.error_deriv_filt * axis->in.kd;
#endif
	
	// Inner loop output = motor correction
	axis->in.pid_result = axis->in.p_result + axis->in.i_result + axis->in.d_result;
	/****************************************************************/
}

/* ======================== YAW RATE PID ======================== */

/**
 * @brief  Yaw Rate PID (Single Loop) - matches M-HIVE reference
 */
void Yaw_Rate_PID_Calculation(pid_loop_t* axis, float set_point_rate, float rate) {
    axis->reference = set_point_rate;
    axis->meas_value = rate;
    
    // P term
    axis->error = axis->reference - axis->meas_value;
    axis->p_result = axis->error * axis->kp;
    
    // I term
    axis->error_sum += axis->error * PID_DT;
    axis->error_sum = constrain(axis->error_sum, -ERR_SUM_MAX, ERR_SUM_MAX);
    axis->i_result = axis->error_sum * axis->ki;
    
    // D term: derivative of rate = angular acceleration (as in M-HIVE reference)
    axis->error_deriv = -(axis->meas_value - axis->meas_value_prev) / PID_DT;
    axis->meas_value_prev = axis->meas_value;
    
    // Low-pass filter for D term
    axis->error_deriv_filt = axis->error_deriv_filt * 0.5f + axis->error_deriv * 0.5f;
    axis->d_result = axis->error_deriv_filt * axis->kd;
    
    axis->pid_result = axis->p_result + axis->i_result + axis->d_result;
}

/* ======================== RESET & INIT ======================== */

void FlightController_Reset(flight_controller_t *fc) {
    // Reset Roll
    fc->roll.out.error_sum = 0; fc->roll.in.error_sum = 0;
    fc->roll.out.meas_value_prev = 0; fc->roll.in.meas_value_prev = 0;
    fc->roll.out.error_deriv_filt = 0; fc->roll.in.error_deriv_filt = 0;
    
    // Reset Pitch
    fc->pitch.out.error_sum = 0; fc->pitch.in.error_sum = 0;
    fc->pitch.out.meas_value_prev = 0; fc->pitch.in.meas_value_prev = 0;
    fc->pitch.out.error_deriv_filt = 0; fc->pitch.in.error_deriv_filt = 0;
    
    // Reset Yaw
    fc->yaw.error_sum = 0;
    fc->yaw.meas_value_prev = 0;
    fc->yaw.error_deriv_filt = 0;
    
    fc->motor_fl = fc->motor_fr = fc->motor_bl = fc->motor_br = 0.0f;
}

void FlightController_Init(flight_controller_t *fc) {
    
    // ===== ROLL GAINS =====
    // Outer (Angle) - outputs desired rate (deg/s)
    fc->roll.out.kp = 30.0f;      // Angle error (deg) -> rate command (deg/s)
    fc->roll.out.ki = 0.5f;      // Integral - removes steady state error
    fc->roll.out.kd = 1.5f;      // D uses gyro directly (no /DT amplification)
    
    // Inner (Rate) - outputs motor correction
    fc->roll.in.kp = 8.5f;       // Rate error -> motor output
    fc->roll.in.ki = 0.5f;       // Integral for rate tracking
    fc->roll.in.kd = 0.22f;
    
    // ===== PITCH GAINS =====
    // Outer (Angle)
    fc->pitch.out.kp = 30.0f;
    fc->pitch.out.ki = 0.8f;
    fc->pitch.out.kd = 1.5f;
    
    // Inner (Rate)
    fc->pitch.in.kp = 7.0f;
    fc->pitch.in.ki = 0.5f;
    fc->pitch.in.kd = 0.2f;    // MUST BE TINY!

    // ===== YAW GAINS (Rate only) =====
    fc->yaw.kp = 15.0f;
    fc->yaw.ki = 8.0f;
    fc->yaw.kd = 0.0f;           // Yaw D usually 0 (no need for rate derivative)

    FlightController_Reset(fc);
}

/* ======================== UPDATE ======================== */

void FlightController_Update(flight_controller_t *fc,
                             const euler_t *euler,
                             float gyro_roll, float gyro_pitch, float gyro_yaw,
                             uint16_t ibus_throttle,
                             float target_roll, float target_pitch, float target_yaw_rate) {

    // 1. Run PID Calculations
    Double_Roll_Pitch_PID_Calculation(&fc->roll, target_roll, euler->roll, gyro_roll);
    Double_Roll_Pitch_PID_Calculation(&fc->pitch, target_pitch, euler->pitch, gyro_pitch);
    Yaw_Rate_PID_Calculation(&fc->yaw, target_yaw_rate, gyro_yaw);


    // 2. Get Corrections (Inner loop output is the final correction for motors)
    float roll_corr = fc->roll.in.pid_result;
    float pitch_corr = fc->pitch.in.pid_result;
    float yaw_corr = fc->yaw.pid_result;

    // 3. Safety: Reset Integral if Throttle is low
    if (ibus_throttle < 1050) {
        fc->roll.out.error_sum = 0; fc->roll.in.error_sum = 0;
        fc->pitch.out.error_sum = 0; fc->pitch.in.error_sum = 0;
        fc->yaw.error_sum = 0;
    }

    // 4. Motor Mixing (OneShot125 ticks: 10294-20588)
    // OneShot range: 10294 (125µs min) to 20588 (250µs max)
    // Usable range = 10294 ticks (20588 - 10294)
    // ibus_throttle: 1000-2000, so span = 1000
    // Throttle maps: (ibus - 1000) * 8.2352  --> 80% max throttle (~8235)
    // Leave ~2059 headroom for PID corrections
    
    float throttle_oneshot = (float)(ibus_throttle - 1000) * 8.2352f;
    float base_oneshot = 10808.0f + throttle_oneshot;

    // PID corrections are already in correct scale (gyro rate based)
    // Direct addition to OneShot ticks
    float roll_os = roll_corr;
    float pitch_os = pitch_corr;
    float yaw_os = yaw_corr;

    // Signs based on user layout:
    // FL (2): Throttle - Roll + Pitch
    // FR (1): Throttle - Roll - Pitch
    // BL (3): Throttle + Roll + Pitch
    // BR (4): Throttle + Roll - Pitch
    
    fc->motor_fl = (uint16_t)(base_oneshot - roll_os + pitch_os + yaw_os);
    fc->motor_fr = (uint16_t)(base_oneshot - roll_os - pitch_os - yaw_os);
    fc->motor_bl = (uint16_t)(base_oneshot + roll_os + pitch_os - yaw_os);
    fc->motor_br = (uint16_t)(base_oneshot + roll_os - pitch_os + yaw_os);


    
    // // Clamp to valid OneShot range
    if (fc->motor_fl < 10808) fc->motor_fl = 10808;
    if (fc->motor_fr < 10808) fc->motor_fr = 10808;
    if (fc->motor_bl < 10808) fc->motor_bl = 10808;
    if (fc->motor_br < 10808) fc->motor_br = 10808;
    if (fc->motor_fl > 20588) fc->motor_fl = 20588;
    if (fc->motor_fr > 20588) fc->motor_fr = 20588;
    if (fc->motor_bl > 20588) fc->motor_bl = 20588;
    if (fc->motor_br > 20588) fc->motor_br = 20588;  
}
