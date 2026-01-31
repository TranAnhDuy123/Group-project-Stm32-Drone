#ifndef UART_COMM_H
#define UART_COMM_H

#include "main.h"
#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

// UART2 <-> ESP32 framed protocol
// Frame: 0xAA 0x55 | msg_id | len | payload[len] | chk(xor of msg_id,len,payload)
#define UARTCOMM_PKT_HDR0   0xAA
#define UARTCOMM_PKT_HDR1   0x55

#define UARTCOMM_MSG_IMU_RAW     0x01   // ax,ay,az (mg) , gx,gy,gz (0.1 dps) -> 6 * int16 = 12 bytes
#define UARTCOMM_MSG_RPY         0x02   // roll,pitch,yaw degrees*100 -> 3 * int16 = 6 bytes
#define UARTCOMM_MSG_PID         0x03   // kp,ki,kd (x1000) -> 3 * int16 = 6 bytes
#define UARTCOMM_MSG_TARGET_RPY  0x04   // desired roll,pitch,yaw degrees*100 -> 3 * int16 = 6 bytes
#define UARTCOMM_MSG_THROTTLE    0x05   // current throttle percent*10 -> int16 = 2 bytes
#define UARTCOMM_MSG_CMD         0x10   // kp,ki,kd (x1000), roll,pitch,yawRate (x100) -> 6*int16=12
#define UARTCOMM_MSG_PID_SET     0x11   // axis(1byte) + kp,ki,kd (x1000) -> 1 + 3*int16 = 7 bytes
#define UARTCOMM_MSG_STEP_TEST   0x12   // axis(1byte) + amplitude_deg100(int16) + duration_ms(uint16) = 5 bytes

// Axis IDs for PID_SET and STEP_TEST
#define AXIS_ROLL_OUT   0
#define AXIS_ROLL_IN    1
#define AXIS_PITCH_OUT  2
#define AXIS_PITCH_IN   3
#define AXIS_YAW        4

typedef struct {
  float kp;
  float ki;
  float kd;
  float target_roll_deg;
  float target_pitch_deg;
  float target_yaw_rate_dps;
} UartComm_LinkCmd;

// Step test state
typedef struct {
  uint8_t active;         // 0=inactive, 1=active
  uint8_t axis;           // 0=roll, 1=pitch, 2=yaw
  float amplitude_deg;    // step amplitude in degrees
  uint32_t start_tick;    // when step started
  uint32_t duration_ms;   // how long to hold step
} StepTest_t;

extern volatile StepTest_t g_step_test;

// Binds UARTs + core state.
// - huart1: iBus RX (and optional debug TX via printf)
// - huart2: framed binary protocol link to ESP32
void UartComm_Init(UART_HandleTypeDef *huart1,
                   UART_HandleTypeDef *huart2,
                   flight_controller_t *fc,
                   float *user_throttle,
                   uint8_t *armed);

// iBus: returns 1 when a fresh 32-byte frame is available and copies it to out32.
int UartComm_IbusTryGetFrame(uint8_t out32[32]);

// UART2: returns 1 when a fresh CMD packet arrived.
int UartComm_LinkTryGetCmd(UartComm_LinkCmd *out);

// UART2 telemetry helpers
void UartComm_SendPidPacket(void);
void UartComm_SendAllPidGains(void);  // Send all 5 axis gains
void UartComm_SendImuPacket(int16_t ax_mg, int16_t ay_mg, int16_t az_mg,
                            int16_t gx_dps10, int16_t gy_dps10, int16_t gz_dps10);
void UartComm_SendRpyPacket(int16_t roll_deg100, int16_t pitch_deg100, int16_t yaw_deg100);
void UartComm_SendTargetRpyPacket(int16_t roll_deg100, int16_t pitch_deg100, int16_t yaw_deg100);
void UartComm_SendThrottlePacket(int16_t throttle_pct10);

// Optional text helpers over UART1 (uses bound fc/throttle/armed)
void UartComm_SendCurrentGainsText(void);

#ifdef __cplusplus
}
#endif

#endif
