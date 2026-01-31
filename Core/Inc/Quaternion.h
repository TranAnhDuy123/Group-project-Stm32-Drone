#ifndef _QUATERNION_H
#define _QUATERNION_H

#include "main.h"
#include <math.h>

// NOTE: This project uses ICM20602. These are the fused attitude angles from IMU quaternion.
extern float IMU_Roll;
extern float IMU_Pitch;
extern float IMU_Yaw;

// Quaternion in [x,y,z,w] (matches many embedded examples)
extern float IMU_Q[4];

void IMUQuat_Init(void);

// Gyro in deg/s, accel in g, dt in seconds (e.g. 0.004f at 250Hz)
void IMUQuat_Update(float gx_dps, float gy_dps, float gz_dps,
					float ax_g, float ay_g, float az_g,
					float dt);

void IMUQuat_GetEuler(float *roll_deg, float *pitch_deg, float *yaw_deg);

// Legacy helper (kept, but no longer required by the flight code)
void Quaternion_Update(float* q);
float invSqrt(float x);

#endif
