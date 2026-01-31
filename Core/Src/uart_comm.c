#include "uart_comm.h"

#include <string.h>
#include <stdio.h>

// Step test global state
volatile StepTest_t g_step_test = {0};

// Bound handles/state
static UART_HandleTypeDef *s_huart1 = NULL;
static UART_HandleTypeDef *s_huart2 = NULL;
static flight_controller_t *s_fc = NULL;
static float *s_user_throttle = NULL;
static uint8_t *s_armed = NULL;

// ---------------- iBus (UART1) ----------------
static volatile uint8_t s_ibus_rx_cplt_flag = 0;
static volatile uint8_t s_ibus_rx_idx = 0;
static uint8_t s_ibus_rx_buf[32];
static uint8_t s_uart1_rx_byte = 0;

int UartComm_IbusTryGetFrame(uint8_t out32[32])
{
  if (!out32) return 0;
  if (!s_ibus_rx_cplt_flag) return 0;

  __disable_irq();
  s_ibus_rx_cplt_flag = 0;
  memcpy(out32, (const void*)s_ibus_rx_buf, 32);
  __enable_irq();

  return 1;
}

static void ibus_process_byte(uint8_t b)
{
  if (s_ibus_rx_idx == 0) {
    if (b == 0x20) {
      s_ibus_rx_buf[s_ibus_rx_idx++] = b;
    }
    return;
  }

  if (s_ibus_rx_idx == 1) {
    if (b == 0x40) {
      s_ibus_rx_buf[s_ibus_rx_idx++] = b;
    } else {
      s_ibus_rx_idx = 0;
      if (b == 0x20) {
        s_ibus_rx_buf[s_ibus_rx_idx++] = b;
      }
    }
    return;
  }

  s_ibus_rx_buf[s_ibus_rx_idx++] = b;
  if (s_ibus_rx_idx >= 32) {
    s_ibus_rx_cplt_flag = 1;
    s_ibus_rx_idx = 0;
  }
}

// ---------------- UART2 framed protocol ----------------

typedef enum {
  PS_WAIT_HDR0 = 0,
  PS_WAIT_HDR1,
  PS_WAIT_ID,
  PS_WAIT_LEN,
  PS_WAIT_PAYLOAD,
  PS_WAIT_CHK,
} ParseState;

static uint8_t s_uart2_rx_byte = 0;
static ParseState s_pstate = PS_WAIT_HDR0;
static uint8_t s_cur_msg_id = 0;
static uint8_t s_cur_len = 0;
static uint8_t s_payload[32];
static uint8_t s_payload_idx = 0;
static uint8_t s_chk_xor = 0;

static volatile uint8_t s_cmd_ready = 0;
static UartComm_LinkCmd s_last_cmd;

int UartComm_LinkTryGetCmd(UartComm_LinkCmd *out)
{
  if (!out) return 0;
  if (!s_cmd_ready) return 0;

  __disable_irq();
  s_cmd_ready = 0;
  *out = s_last_cmd;
  __enable_irq();

  return 1;
}

static uint8_t pkt_checksum(uint8_t msg_id, uint8_t len, const uint8_t *pl)
{
  uint8_t x = 0;
  x ^= msg_id;
  x ^= len;
  for (uint8_t i = 0; i < len; i++) x ^= pl[i];
  return x;
}

static void uart2_send_packet(uint8_t msg_id, const uint8_t *pl, uint8_t len)
{
  if (!s_huart2) return;
  if (len > 32) return;

  uint8_t frame[4 + 32 + 1];
  frame[0] = UARTCOMM_PKT_HDR0;
  frame[1] = UARTCOMM_PKT_HDR1;
  frame[2] = msg_id;
  frame[3] = len;
  if (len > 0 && pl != NULL) {
    memcpy(&frame[4], pl, len);
  }
  frame[4 + len] = pkt_checksum(msg_id, len, pl);
  // Use short timeout (5ms) to avoid blocking too long
  HAL_UART_Transmit(s_huart2, frame, (uint16_t)(5u + len), 5);
}

static void uart2_handle_cmd(const uint8_t *pl, uint8_t len)
{
  if (len != 12) return;

  int16_t kp_i = (int16_t)((pl[0] << 8) | pl[1]);
  int16_t ki_i = (int16_t)((pl[2] << 8) | pl[3]);
  int16_t kd_i = (int16_t)((pl[4] << 8) | pl[5]);
  int16_t r_i  = (int16_t)((pl[6] << 8) | pl[7]);
  int16_t p_i  = (int16_t)((pl[8] << 8) | pl[9]);
  int16_t y_i  = (int16_t)((pl[10] << 8) | pl[11]);

  s_last_cmd.kp = ((float)kp_i) / 100.0f;
  s_last_cmd.ki = ((float)ki_i) / 100.0f;
  s_last_cmd.kd = ((float)kd_i) / 100.0f;
  s_last_cmd.target_roll_deg = ((float)r_i) / 100.0f;
  s_last_cmd.target_pitch_deg = ((float)p_i) / 100.0f;
  s_last_cmd.target_yaw_rate_dps = ((float)y_i) / 100.0f;

  s_cmd_ready = 1;

  // Legacy: apply to inner loops only (backward compatible)
  if (s_fc) {
    s_fc->roll.in.kp = s_last_cmd.kp;
    s_fc->roll.in.ki = s_last_cmd.ki;
    s_fc->roll.in.kd = s_last_cmd.kd;
    s_fc->pitch.in.kp = s_last_cmd.kp;
    s_fc->pitch.in.ki = s_last_cmd.ki;
    s_fc->pitch.in.kd = s_last_cmd.kd;
    FlightController_Reset(s_fc);
  }

  UartComm_SendPidPacket();
}

// New: Handle PID_SET for specific axis
static void uart2_handle_pid_set(const uint8_t *pl, uint8_t len)
{
  if (len != 7 || !s_fc) return;

  uint8_t axis = pl[0];
  int16_t kp_i = (int16_t)((pl[1] << 8) | pl[2]);
  int16_t ki_i = (int16_t)((pl[3] << 8) | pl[4]);
  int16_t kd_i = (int16_t)((pl[5] << 8) | pl[6]);

  float kp = ((float)kp_i) / 100.0f;
  float ki = ((float)ki_i) / 100.0f;
  float kd = ((float)kd_i) / 100.0f;

  switch (axis) {
    case AXIS_ROLL_OUT:
      s_fc->roll.out.kp = kp; s_fc->roll.out.ki = ki; s_fc->roll.out.kd = kd;
      break;
    case AXIS_ROLL_IN:
      s_fc->roll.in.kp = kp; s_fc->roll.in.ki = ki; s_fc->roll.in.kd = kd;
      break;
    case AXIS_PITCH_OUT:
      s_fc->pitch.out.kp = kp; s_fc->pitch.out.ki = ki; s_fc->pitch.out.kd = kd;
      break;
    case AXIS_PITCH_IN:
      s_fc->pitch.in.kp = kp; s_fc->pitch.in.ki = ki; s_fc->pitch.in.kd = kd;
      break;
    case AXIS_YAW:
      s_fc->yaw.kp = kp; s_fc->yaw.ki = ki; s_fc->yaw.kd = kd;
      break;
    default:
      return;
  }

  UartComm_SendAllPidGains();
}

// New: Handle STEP_TEST command
static void uart2_handle_step_test(const uint8_t *pl, uint8_t len)
{
  if (len != 5) return;

  uint8_t axis = pl[0];
  int16_t amp_deg100 = (int16_t)((pl[1] << 8) | pl[2]);
  uint16_t dur_ms = (uint16_t)((pl[3] << 8) | pl[4]);

  g_step_test.axis = axis;  // 0=roll, 1=pitch, 2=yaw
  g_step_test.amplitude_deg = ((float)amp_deg100) / 100.0f;
  g_step_test.duration_ms = dur_ms;
  g_step_test.start_tick = 0;  // Will be set when step starts
  g_step_test.active = 1;
}

static void uart2_process_byte(uint8_t b)
{
  switch (s_pstate) {
    case PS_WAIT_HDR0:
      if (b == UARTCOMM_PKT_HDR0) s_pstate = PS_WAIT_HDR1;
      break;
    case PS_WAIT_HDR1:
      if (b == UARTCOMM_PKT_HDR1) s_pstate = PS_WAIT_ID;
      else s_pstate = PS_WAIT_HDR0;
      break;
    case PS_WAIT_ID:
      s_cur_msg_id = b;
      s_chk_xor = 0;
      s_chk_xor ^= s_cur_msg_id;
      s_pstate = PS_WAIT_LEN;
      break;
    case PS_WAIT_LEN:
      s_cur_len = b;
      s_chk_xor ^= s_cur_len;
      s_payload_idx = 0;
      if (s_cur_len == 0) s_pstate = PS_WAIT_CHK;
      else if (s_cur_len <= sizeof(s_payload)) s_pstate = PS_WAIT_PAYLOAD;
      else s_pstate = PS_WAIT_HDR0;
      break;
    case PS_WAIT_PAYLOAD:
      s_payload[s_payload_idx++] = b;
      s_chk_xor ^= b;
      if (s_payload_idx >= s_cur_len) s_pstate = PS_WAIT_CHK;
      break;
    case PS_WAIT_CHK:
      if (b == s_chk_xor) {
        if (s_cur_msg_id == UARTCOMM_MSG_CMD) {
          uart2_handle_cmd(s_payload, s_cur_len);
        } else if (s_cur_msg_id == UARTCOMM_MSG_PID_SET) {
          uart2_handle_pid_set(s_payload, s_cur_len);
        } else if (s_cur_msg_id == UARTCOMM_MSG_STEP_TEST) {
          uart2_handle_step_test(s_payload, s_cur_len);
        }
      }
      s_pstate = PS_WAIT_HDR0;
      break;
    default:
      s_pstate = PS_WAIT_HDR0;
      break;
  }
}

void UartComm_SendPidPacket(void)
{
  if (!s_fc) return;
  int16_t kp_i = (int16_t)(s_fc->roll.in.kp * 100.0f);
  int16_t ki_i = (int16_t)(s_fc->roll.in.ki * 100.0f);
  int16_t kd_i = (int16_t)(s_fc->roll.in.kd * 100.0f);
  uint8_t pl[6];
  pl[0] = (uint8_t)((kp_i >> 8) & 0xFF); pl[1] = (uint8_t)(kp_i & 0xFF);
  pl[2] = (uint8_t)((ki_i >> 8) & 0xFF); pl[3] = (uint8_t)(ki_i & 0xFF);
  pl[4] = (uint8_t)((kd_i >> 8) & 0xFF); pl[5] = (uint8_t)(kd_i & 0xFF);
  uart2_send_packet(UARTCOMM_MSG_PID, pl, 6);
}

// Helper to send one axis PID gains
static void send_axis_pid(uint8_t axis, float kp, float ki, float kd)
{
  int16_t kp_i = (int16_t)(kp * 100.0f);
  int16_t ki_i = (int16_t)(ki * 100.0f);
  int16_t kd_i = (int16_t)(kd * 100.0f);
  uint8_t pl[7];
  pl[0] = axis;
  pl[1] = (uint8_t)((kp_i >> 8) & 0xFF); pl[2] = (uint8_t)(kp_i & 0xFF);
  pl[3] = (uint8_t)((ki_i >> 8) & 0xFF); pl[4] = (uint8_t)(ki_i & 0xFF);
  pl[5] = (uint8_t)((kd_i >> 8) & 0xFF); pl[6] = (uint8_t)(kd_i & 0xFF);
  uart2_send_packet(UARTCOMM_MSG_PID_SET, pl, 7);
}

void UartComm_SendAllPidGains(void)
{
  if (!s_fc) return;
  send_axis_pid(AXIS_ROLL_OUT,  s_fc->roll.out.kp,  s_fc->roll.out.ki,  s_fc->roll.out.kd);
  send_axis_pid(AXIS_ROLL_IN,   s_fc->roll.in.kp,   s_fc->roll.in.ki,   s_fc->roll.in.kd);
  send_axis_pid(AXIS_PITCH_OUT, s_fc->pitch.out.kp, s_fc->pitch.out.ki, s_fc->pitch.out.kd);
  send_axis_pid(AXIS_PITCH_IN,  s_fc->pitch.in.kp,  s_fc->pitch.in.ki,  s_fc->pitch.in.kd);
  send_axis_pid(AXIS_YAW,       s_fc->yaw.kp,       s_fc->yaw.ki,       s_fc->yaw.kd);
}

void UartComm_SendImuPacket(int16_t ax_mg, int16_t ay_mg, int16_t az_mg,
                            int16_t gx_dps10, int16_t gy_dps10, int16_t gz_dps10)
{
  uint8_t pl[12];
  pl[0]  = (uint8_t)((ax_mg >> 8) & 0xFF);    pl[1]  = (uint8_t)(ax_mg & 0xFF);
  pl[2]  = (uint8_t)((ay_mg >> 8) & 0xFF);    pl[3]  = (uint8_t)(ay_mg & 0xFF);
  pl[4]  = (uint8_t)((az_mg >> 8) & 0xFF);    pl[5]  = (uint8_t)(az_mg & 0xFF);
  pl[6]  = (uint8_t)((gx_dps10 >> 8) & 0xFF); pl[7]  = (uint8_t)(gx_dps10 & 0xFF);
  pl[8]  = (uint8_t)((gy_dps10 >> 8) & 0xFF); pl[9]  = (uint8_t)(gy_dps10 & 0xFF);
  pl[10] = (uint8_t)((gz_dps10 >> 8) & 0xFF); pl[11] = (uint8_t)(gz_dps10 & 0xFF);
  uart2_send_packet(UARTCOMM_MSG_IMU_RAW, pl, 12);
}

void UartComm_SendRpyPacket(int16_t roll_deg100, int16_t pitch_deg100, int16_t yaw_deg100)
{
  uint8_t pl[6];
  pl[0] = (uint8_t)((roll_deg100 >> 8) & 0xFF);  pl[1] = (uint8_t)(roll_deg100 & 0xFF);
  pl[2] = (uint8_t)((pitch_deg100 >> 8) & 0xFF); pl[3] = (uint8_t)(pitch_deg100 & 0xFF);
  pl[4] = (uint8_t)((yaw_deg100 >> 8) & 0xFF);   pl[5] = (uint8_t)(yaw_deg100 & 0xFF);
  uart2_send_packet(UARTCOMM_MSG_RPY, pl, 6);
}

void UartComm_SendTargetRpyPacket(int16_t roll_deg100, int16_t pitch_deg100, int16_t yaw_deg100)
{
  uint8_t pl[6];
  pl[0] = (uint8_t)((roll_deg100 >> 8) & 0xFF);  pl[1] = (uint8_t)(roll_deg100 & 0xFF);
  pl[2] = (uint8_t)((pitch_deg100 >> 8) & 0xFF); pl[3] = (uint8_t)(pitch_deg100 & 0xFF);
  pl[4] = (uint8_t)((yaw_deg100 >> 8) & 0xFF);   pl[5] = (uint8_t)(yaw_deg100 & 0xFF);
  uart2_send_packet(UARTCOMM_MSG_TARGET_RPY, pl, 6);
}

void UartComm_SendThrottlePacket(int16_t throttle_pct10)
{
  uint8_t pl[2];
  pl[0] = (uint8_t)((throttle_pct10 >> 8) & 0xFF);
  pl[1] = (uint8_t)(throttle_pct10 & 0xFF);
  uart2_send_packet(UARTCOMM_MSG_THROTTLE, pl, 2);
}

void UartComm_SendCurrentGainsText(void)
{
  if (!s_huart1 || !s_fc) return;

  char buf[128];
  snprintf(buf, sizeof(buf),
           "[GAINS] R/P: Kp=%.3f Ki=%.3f Kd=%.3f | Yaw: Kp=%.3f Ki=%.3f Kd=%.3f | Armed=%u | Throt=%.1f\r\n",
           s_fc->roll.in.kp, s_fc->roll.in.ki, s_fc->roll.in.kd,
           s_fc->yaw.kp, s_fc->yaw.ki, s_fc->yaw.kd,
           s_armed ? (unsigned)(*s_armed) : 0u,
           s_user_throttle ? (double)(*s_user_throttle) : 0.0);

  HAL_UART_Transmit(s_huart1, (uint8_t*)buf, (uint16_t)strlen(buf), 100);
}

void UartComm_Init(UART_HandleTypeDef *huart1,
                   UART_HandleTypeDef *huart2,
                   flight_controller_t *fc,
                   float *user_throttle,
                   uint8_t *armed)
{
  s_huart1 = huart1;
  s_huart2 = huart2;
  s_fc = fc;
  s_user_throttle = user_throttle;
  s_armed = armed;

  if (s_huart2) {
    HAL_UART_Receive_IT(s_huart2, (uint8_t*)&s_uart2_rx_byte, 1);
  }

  if (s_huart1) {
    HAL_UART_Receive_IT(s_huart1, (uint8_t*)&s_uart1_rx_byte, 1);
  }
}

// Move the RX callback implementation out of main.c to keep it clean.
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == s_huart2) {
    uart2_process_byte(s_uart2_rx_byte);
    HAL_UART_Receive_IT(s_huart2, (uint8_t*)&s_uart2_rx_byte, 1);
    return;
  }

  if (huart == s_huart1) {
    ibus_process_byte(s_uart1_rx_byte);
    HAL_UART_Receive_IT(s_huart1, (uint8_t*)&s_uart1_rx_byte, 1);
    return;
  }
}
