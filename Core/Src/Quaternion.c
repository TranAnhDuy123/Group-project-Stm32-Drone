#include "Quaternion.h"

#define _180_DIV_PI 57.295779515f // = 180 / PI

#define _PI 3.14159265358979323846f
#define _DEG2RAD (_PI / 180.0f)

float IMU_Roll;
float IMU_Pitch;
float IMU_Yaw;

float IMU_Q[4] = {0, 0, 0, 1};

// Internal quaternion state (w,x,y,z)
static float q0 = 1.0f;
static float q1 = 0.0f;
static float q2 = 0.0f;
static float q3 = 0.0f;

// Madgwick filter parameter (bigger = trust accel more, smaller = smoother)
static float beta = 0.10f;

void IMUQuat_Init(void)
{
	q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
	IMU_Q[0] = 0.0f; IMU_Q[1] = 0.0f; IMU_Q[2] = 0.0f; IMU_Q[3] = 1.0f;
	IMU_Roll = 0.0f; IMU_Pitch = 0.0f; IMU_Yaw = 0.0f;
}

void IMUQuat_GetEuler(float *roll_deg, float *pitch_deg, float *yaw_deg)
{
	// Standard aerospace sequence: roll (X), pitch (Y), yaw (Z)
	float roll = atan2f(2.0f*(q0*q1 + q2*q3), 1.0f - 2.0f*(q1*q1 + q2*q2));
	float sp = 2.0f*(q0*q2 - q3*q1);
	if (sp > 1.0f) sp = 1.0f;
	if (sp < -1.0f) sp = -1.0f;
	float pitch = asinf(sp);
	float yaw = atan2f(2.0f*(q0*q3 + q1*q2), 1.0f - 2.0f*(q2*q2 + q3*q3));

	IMU_Roll = roll * _180_DIV_PI;
	IMU_Pitch = pitch * _180_DIV_PI;
	IMU_Yaw = yaw * _180_DIV_PI;

	if (roll_deg) *roll_deg = IMU_Roll;
	if (pitch_deg) *pitch_deg = IMU_Pitch;
	if (yaw_deg) *yaw_deg = IMU_Yaw;
}

void IMUQuat_Update(float gx_dps, float gy_dps, float gz_dps,
					float ax_g, float ay_g, float az_g,
					float dt)
{
	// Convert gyro deg/s -> rad/s
	float gx = gx_dps * _DEG2RAD;
	float gy = gy_dps * _DEG2RAD;
	float gz = gz_dps * _DEG2RAD;

	// Normalize accelerometer
	float norm = ax_g*ax_g + ay_g*ay_g + az_g*az_g;
	if (norm <= 0.0f) {
		// accel invalid; integrate gyro only
		float qDot0 = 0.5f * (-q1*gx - q2*gy - q3*gz);
		float qDot1 = 0.5f * ( q0*gx + q2*gz - q3*gy);
		float qDot2 = 0.5f * ( q0*gy - q1*gz + q3*gx);
		float qDot3 = 0.5f * ( q0*gz + q1*gy - q2*gx);
		q0 += qDot0 * dt;
		q1 += qDot1 * dt;
		q2 += qDot2 * dt;
		q3 += qDot3 * dt;
		norm = invSqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
		q0 *= norm; q1 *= norm; q2 *= norm; q3 *= norm;
		IMU_Q[0] = q1; IMU_Q[1] = q2; IMU_Q[2] = q3; IMU_Q[3] = q0;
		IMUQuat_GetEuler(NULL, NULL, NULL);
		return;
	}
	norm = invSqrt(norm);
	float ax = ax_g * norm;
	float ay = ay_g * norm;
	float az = az_g * norm;

	// Auxiliary variables to avoid repeated arithmetic
	float _2q0 = 2.0f*q0;
	float _2q1 = 2.0f*q1;
	float _2q2 = 2.0f*q2;
	float _2q3 = 2.0f*q3;
	float _4q0 = 4.0f*q0;
	float _4q1 = 4.0f*q1;
	float _4q2 = 4.0f*q2;
	float _8q1 = 8.0f*q1;
	float _8q2 = 8.0f*q2;
	float q0q0 = q0*q0;
	float q1q1 = q1*q1;
	float q2q2 = q2*q2;
	float q3q3 = q3*q3;

	// Gradient decent algorithm corrective step
	float s0 = _4q0*q2q2 + _2q2*ax + _4q0*q1q1 - _2q1*ay;
	float s1 = _4q1*q3q3 - _2q3*ax + 4.0f*q0q0*q1 - _2q0*ay - _4q1 + _8q1*q1q1 + _8q1*q2q2 + _4q1*az;
	float s2 = 4.0f*q0q0*q2 + _2q0*ax + _4q2*q3q3 - _2q3*ay - _4q2 + _8q2*q1q1 + _8q2*q2q2 + _4q2*az;
	float s3 = 4.0f*q1q1*q3 - _2q1*ax + 4.0f*q2q2*q3 - _2q2*ay;

	norm = invSqrt(s0*s0 + s1*s1 + s2*s2 + s3*s3);
	s0 *= norm; s1 *= norm; s2 *= norm; s3 *= norm;

	// Rate of change of quaternion
	float qDot0 = 0.5f * (-q1*gx - q2*gy - q3*gz) - beta*s0;
	float qDot1 = 0.5f * ( q0*gx + q2*gz - q3*gy) - beta*s1;
	float qDot2 = 0.5f * ( q0*gy - q1*gz + q3*gx) - beta*s2;
	float qDot3 = 0.5f * ( q0*gz + q1*gy - q2*gx) - beta*s3;

	// Integrate to yield quaternion
	q0 += qDot0 * dt;
	q1 += qDot1 * dt;
	q2 += qDot2 * dt;
	q3 += qDot3 * dt;

	// Normalize quaternion
	norm = invSqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
	q0 *= norm; q1 *= norm; q2 *= norm; q3 *= norm;

	// Export in [x,y,z,w]
	IMU_Q[0] = q1;
	IMU_Q[1] = q2;
	IMU_Q[2] = q3;
	IMU_Q[3] = q0;

	IMUQuat_GetEuler(NULL, NULL, NULL);
}

void Quaternion_Update(float* q)
{
	float q1, q2, q3, q4;
	float norm;

	norm = invSqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);    // normalize quaternion
	
	q1 = q[0] * norm; //x
	q2 = q[1] * norm; //y
	q3 = q[2] * norm; //z
	q4 = q[3] * norm; //w

	// Legacy conversion: keep behavior, but write into IMU_* for compatibility.
	IMU_Pitch = atan2f(2.0f * (q2*q3 + q1*q4), q1*q1 + q2*q2 - q3*q3 - q4*q4) * _180_DIV_PI;
	IMU_Roll  = -asinf(2.0f * (q2*q4 - q1*q3)) * _180_DIV_PI;
	IMU_Yaw   = atan2f(2.0f * (q1*q2 + q3*q4), q1*q1 - q2*q2 - q3*q3 + q4*q4) * _180_DIV_PI;
}

// Fast inverse square-root
// See: http://en.wikipedia.org/wiki/Fast_inverse_square_root

float invSqrt(float x)
{
	float halfx = 0.5f * x;
	float y = x;
	long i = *(long*)&y;
	i = 0x5f3759df - (i>>1);
	y = *(float*)&i;
	y = y * (1.5f - (halfx * y * y));
	return y;
}
