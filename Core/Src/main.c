/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "ICM20602.h"
#include "pid.h"
#include "oneshot.h"
#include "FS-iA6B.h"
#include "Quaternion.h"
#include "uart_comm.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CRC_HandleTypeDef hcrc;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CRC_Init(void);
/* USER CODE BEGIN PFP */
  // printf() is retargeted in syscalls.c to UART1 (debug).

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
flight_controller_t fc;
float user_throttle = 0.0f;  // Start at 0% - user must set throttle before arming
uint8_t armed = 0;           // 0=DISARMED (motors off), 1=ARMED (motors enabled)
static uint8_t ever_received = 0;  // Have we ever received a valid iBus frame?

// Setpoints (degrees and yaw rate in deg/s)
static float target_roll_deg = 0.0f;
static float target_pitch_deg = 0.0f;
static float target_yaw_rate_dps = 0.0f;

static inline float clampf(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

typedef struct {
  float roll_deg;
  float pitch_deg;
  float yaw_deg;
  float yaw_target_deg;
} control_telemetry_t;

static control_telemetry_t g_ctl = {0};

static volatile uint32_t g_control_ticks = 0;

static void Receiver_UpdateFromIbus(void)
{
  // Track last valid frame time; initialize to current tick to avoid false failsafe on boot
  static uint32_t last_ibus_ms = 0;
  static uint8_t first_call = 1;
  
  uint32_t now_ms = HAL_GetTick();
  
  // On first call, initialize timestamp to now (avoid instant failsafe)
  if (first_call) {
    last_ibus_ms = now_ms;
    first_call = 0;
  }

  // Try to get a frame first
  uint8_t ibus_frame[32];
  if (UartComm_IbusTryGetFrame(ibus_frame)) {
    if (iBus_Check_CHKSUM(ibus_frame, 32) == 1) {
      // Valid frame received: update timestamp and process
      last_ibus_ms = now_ms;
      ever_received = 1;
      iBus_Parsing(ibus_frame, &iBus);

      // Map throttle (LV = 1000..2000 -> 0..100%)
      float throt = ((float)iBus.LV - 1000.0f) * 0.1f;
      user_throttle = clampf(throt, 0.0f, 100.0f);

      // Stick mapping to target angles: ±500 stick units → ±30 degrees
      // Roll:  RH stick (1000-2000, center 1500) → ±30° target angle
      // Pitch: RV stick (1000-2000, center 1500) → ±30° target angle
      // Yaw:   LH stick (1000-2000, center 1500) → ±150°/s target rate
      #define STICK_TO_ANGLE_SCALE  0.06f   // 500 * 0.06 = 30 degrees
      #define STICK_TO_RATE_SCALE   0.30f   // 500 * 0.30 = 150 deg/s
      #define MAX_ANGLE_DEG         30.0f
      #define MAX_YAW_RATE_DPS      150.0f

      float roll_cmd  = ((float)iBus.RH - 1500.0f) * STICK_TO_ANGLE_SCALE; // 
      float pitch_cmd = ((float)iBus.RV - 1500.0f) * STICK_TO_ANGLE_SCALE;
      float yaw_cmd   = ((float)iBus.LH - 1500.0f) * STICK_TO_RATE_SCALE;

      // Clamp to safe limits
      target_roll_deg     = clampf(roll_cmd, -MAX_ANGLE_DEG, MAX_ANGLE_DEG);
      target_pitch_deg    = clampf(pitch_cmd, -MAX_ANGLE_DEG, MAX_ANGLE_DEG);
      target_yaw_rate_dps = clampf(yaw_cmd, -MAX_YAW_RATE_DPS, MAX_YAW_RATE_DPS);
      return;
    }
  }

  // Only trigger failsafe if we've previously received valid frames and now lost signal
  // This prevents instant disarm on boot when iBus hasn't connected yet
  if (ever_received && (now_ms - last_ibus_ms > 500)) {
    if (armed) {
      armed = 0;
      OneShot_Stop();
      printf("[FAILSAFE] No iBus for 500ms, DISARMED\r\n");
    }
    user_throttle = 0.0f;
  }
}

static void Link_UpdateFromEsp32(void)
{
  UartComm_LinkCmd link_cmd;
  if (!UartComm_LinkTryGetCmd(&link_cmd)) {
    return;
  }

  // Gains are already applied inside uart_comm.c; apply setpoints here.
  target_roll_deg = link_cmd.target_roll_deg;
  target_pitch_deg = link_cmd.target_pitch_deg;
  target_yaw_rate_dps = link_cmd.target_yaw_rate_dps;
}

// Step response helper: returns offset to add to target
static float StepTest_GetOffset(uint8_t axis_check, uint32_t now_ms)
{
  if (!g_step_test.active) return 0.0f;
  
  // Start tick on first call
  if (g_step_test.start_tick == 0) {
    g_step_test.start_tick = now_ms;
  }
  
  // Check if step expired
  if ((now_ms - g_step_test.start_tick) >= g_step_test.duration_ms) {
    g_step_test.active = 0;
    return 0.0f;
  }
  
  // Return amplitude only for matching axis
  if (g_step_test.axis == axis_check) {
    return g_step_test.amplitude_deg;
  }
  return 0.0f;
}

static void ControlLoop_Step_250Hz(void)
{
  // Toggle PC13 every control-loop run
  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);

  if (!armed) {
    OneShot_Stop();
    return;
  }

  // ========== DIRECT MIXER (No PID) ==========
  // Throttle: LV 1000-2000 → 0-75% (capped)
  // Roll:     RH 1000-2000, center 1500 → ±15% correction
  // Pitch:    RV 1000-2000, center 1500 → ±15% correction
  // Yaw:      LH 1000-2000, center 1500 → ±15% correction

  #define MAX_THROTTLE_PCT  75.0f
  #define MAX_CORRECTION_PCT 15.0f

  // Read accel + gyro raw
  short accel_raw[3];
  short gyro_raw[3];
  ICM20602_Get6AxisRawData(accel_raw, gyro_raw);

  ICM20602.gyro_x_raw = gyro_raw[0];
  ICM20602.gyro_y_raw = gyro_raw[1];
  ICM20602.gyro_z_raw = gyro_raw[2];

  // UPSIDE DOWN MOUNTING (Rotated 180 deg around Roll axis): X same, Y/Z inverted
  ICM20602.gyro_x =  (float)ICM20602.gyro_x_raw * (2000.0f / 32768.0f);
  ICM20602.gyro_y = -(float)ICM20602.gyro_y_raw * (2000.0f / 32768.0f);
  ICM20602.gyro_z = -(float)ICM20602.gyro_z_raw * (2000.0f / 32768.0f);

  // Telemetry packet to ESP32 (scaled to fit int16): accel mg, gyro 0.1 dps
  int16_t ax_mg = (int16_t)((float)accel_raw[0] * (1000.0f / 2048.0f));
  int16_t ay_mg = (int16_t)(-(float)accel_raw[1] * (1000.0f / 2048.0f));
  int16_t az_mg = (int16_t)(-(float)accel_raw[2] * (1000.0f / 2048.0f));

  int16_t gx_dps10 = (int16_t)(ICM20602.gyro_x * 10.0f);
  int16_t gy_dps10 = (int16_t)(ICM20602.gyro_y * 10.0f);
  int16_t gz_dps10 = (int16_t)(ICM20602.gyro_z * 10.0f);
  // IMU telemetry removed from control loop to reduce UART blocking
  // (Moved to main loop telemetry section at 50Hz)

  // Quaternion fusion (gyro+accel)
  float ax_g = (float)ax_mg / 1000.0f;
  float ay_g = (float)ay_mg / 1000.0f;
  float az_g = (float)az_mg / 1000.0f;
  IMUQuat_Update(ICM20602.gyro_x, ICM20602.gyro_y, ICM20602.gyro_z, ax_g, ay_g, az_g, PID_DT);

  IMUQuat_GetEuler(&g_ctl.roll_deg, &g_ctl.pitch_deg, &g_ctl.yaw_deg);

  // Keep yaw in [-180, 180] for plotting
  if (g_ctl.yaw_deg > 180.0f) g_ctl.yaw_deg -= 360.0f;
  if (g_ctl.yaw_deg < -180.0f) g_ctl.yaw_deg += 360.0f;

  // Desired yaw for UI overlay (integrate desired yaw rate)
  g_ctl.yaw_target_deg += target_yaw_rate_dps * PID_DT;
  if (g_ctl.yaw_target_deg > 180.0f) g_ctl.yaw_target_deg -= 360.0f;
  if (g_ctl.yaw_target_deg < -180.0f) g_ctl.yaw_target_deg += 360.0f;
  euler_t euler = {0};
  euler.roll = g_ctl.roll_deg;
  euler.pitch = g_ctl.pitch_deg;
  euler.yaw = g_ctl.yaw_deg;

  // Apply step test offset if active
  uint32_t now_ms = HAL_GetTick();
  float step_roll  = StepTest_GetOffset(0, now_ms);  // axis 0 = roll
  float step_pitch = StepTest_GetOffset(1, now_ms);  // axis 1 = pitch
  float step_yaw   = StepTest_GetOffset(2, now_ms);  // axis 2 = yaw

  // Run PID Loop (Double Loop)
  // Pass raw iBus.LV (1000-2000) for throttle
  FlightController_Update(&fc,
                              &euler,
                              ICM20602.gyro_x, ICM20602.gyro_y, ICM20602.gyro_z,
                              (uint16_t)iBus.LV,
                              target_roll_deg + step_roll, 
                              target_pitch_deg + step_pitch,
                              target_yaw_rate_dps + step_yaw);

  // Pass motor CCR ticks directly (Order: FR, FL, BL, BR to match layout 1,2,3,4)
  OneShot_WriteTicks(fc.motor_fr, fc.motor_fl, fc.motor_bl, fc.motor_br);
}


static void I2C_Scan_Bus(void)
{
  printf("[I2C] Scanning...\r\n");
  for (uint8_t addr7 = 0x08; addr7 < 0x78; addr7++) {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr7 << 1), 2, 20) == HAL_OK) {
      printf("[I2C] Found 0x%02X\r\n", addr7);
    }
  }
  printf("[I2C] Scan done.\r\n");
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_CRC_Init();
  /* USER CODE BEGIN 2 */

  HAL_Delay(200);
  printf("\r\n=== STM32 + ICM20602 (Simple Gyro PID) ===\r\n");

  // CRITICAL: Initialize and calibrate ESCs FIRST before anything else
  // This prevents the ESC from receiving signal before proper calibration
  OneShot_Init(&htim1);
  printf("[INIT] ESC Calibration - CONNECT BATTERY when prompted\r\n");
 OneShot_CalibrateESC();
  OneShot_Stop();  // Stop motors after calibration
  
  // UART1: iBus RX, UART2: ESP32 link
  UartComm_Init(&huart1, &huart2, &fc, &user_throttle, &armed);

  // Now initialize everything else
  FlightController_Init(&fc);
  UartComm_SendCurrentGainsText();

  // Init attitude estimator (quaternion fusion)
  IMUQuat_Init();

  // Send initial PID gains to ESP32
  UartComm_SendPidPacket();

  // Simple I2C scan (PB6=SCL, PB7=SDA for I2C1 on many STM32F4 boards)
  I2C_Scan_Bus();

  // Init IMU (I2C + registers)
  if (ICM20602_Initialization() != 0) {
	  printf("[IMU] ICM20602 init FAILED\r\n");
  } else {
	  printf("[IMU] ICM20602 ready\r\n");
  }
  HAL_Delay(4000);

  // Safety Check:
  // - Wait until we have a real iBus signal.
  // - Require throttle low.
  // - Require SwA transition OFF -> ON (previous state) to avoid auto-arming
  //   if the switch is already ON during boot.
  printf("[ARM] Waiting: iBus OK, Throttle MIN, then toggle SwA OFF->ON to arm...\r\n");
  uint16_t prev_swa = 0;
  uint8_t saw_swa_off = 0;
  uint8_t saw_throttle_low = 0;

  while (1) {
    Receiver_UpdateFromIbus();

    if (!ever_received) {
      HAL_Delay(20);
      continue;
    }

    if (iBus.LV < 1070) saw_throttle_low = 1;
    if (iBus.SwA <= 1400) saw_swa_off = 1;

    // Arm only on rising edge to ON, while throttle is low.
    if (saw_throttle_low && saw_swa_off && (prev_swa <= 1400) && (iBus.SwA >= 1400) && (iBus.LV < 1070)) {
      armed = 1;
      break;
    }

    prev_swa = iBus.SwA;
    HAL_Delay(20);
  }
  printf("[ARM] ARMED! Sending idle signal to ESCs...\r\n");
  
  // CRITICAL: Send minimum throttle to ESCs so they register "armed" state
  // ESCs need to see valid PWM before they respond to throttle commands
  for (int i = 0; i < 250; i++) {  // 250 * 8ms = 2 seconds
    OneShot_WriteTicks(10294, 10294, 10294, 10294);
    HAL_Delay(8);
  }
  printf("[ARM] ESCs ready, starting control loop!\r\n");

  // Start TIM3 as 250Hz (4ms) control-loop scheduler
  HAL_TIM_Base_Start_IT(&htim3);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  // Simple rate PID (gyro only). Setpoint rates are 0 (self-level-ish damping).
  // Tuning via UART: RP/RI/RD and YP/YI/YD. Use THROT and ARM 1 to spin.

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//    (optional) UART debug CLI was removed from main.c to keep it clean.

    Receiver_UpdateFromIbus();

    // Immediate DISARM and HALT: if SwA goes OFF, motors must stop and program must wait.
    if (ever_received && (iBus.SwA <= 1400)) {
      if (armed) {
        armed = 0;
        user_throttle = 0.0f;
        OneShot_Stop();
        FlightController_Reset(&fc);
//        HAL_Delay(4000);
      }
    }
    if (iBus.LV <= 1080 && (iBus.SwA >= 1400)) {
    	if(!armed){
    		armed = 1;
    		FlightController_Reset(&fc);
//        HAL_Delay(4000);
    	}
    }
    Link_UpdateFromEsp32();

    // Tick-based control loop: consume ticks from TIM3 ISR
    uint32_t ticks_snapshot = g_control_ticks;
    static uint32_t processed_ticks = 0;
    static uint32_t telemetry_div = 0;

    // LAG PROTECTION: If we are more than 2 ticks behind, drop frames to catch up.
    // This prevents a "death spiral" where processing takes > 4ms and we never catch up.
    if (ticks_snapshot > processed_ticks + 2) {
        processed_ticks = ticks_snapshot - 1; 
    }

    // If disarmed, drop any pending ticks so we don't "catch up" later.
    if (!armed) {
      processed_ticks = ticks_snapshot;
      OneShot_Stop(); // Ensure motors are off
      continue;
    }

    while (processed_ticks < ticks_snapshot) {
      processed_ticks++;
      ControlLoop_Step_250Hz();

      // Send telemetry every 40th tick (1000Hz / 40 = 25Hz) to avoid blocking UART RX
      telemetry_div++;
      if (telemetry_div >= 40) {
        telemetry_div = 0;
        
        // Only send telemetry if enabled. 
        // In a real flight with no telemetry needed, comment these out or use DMA.
        #define TELEMETRY_ENABLED 1
        #ifdef TELEMETRY_ENABLED
          int16_t r100 = (int16_t)(g_ctl.roll_deg * 100.0f);
          int16_t p100 = (int16_t)(g_ctl.pitch_deg * 100.0f);
          int16_t y100 = (int16_t)(g_ctl.yaw_deg * 100.0f);
          UartComm_SendRpyPacket(r100, p100, y100);

          int16_t t10 = (int16_t)clampf(user_throttle * 10.0f, 0.0f, 1000.0f);
          UartComm_SendThrottlePacket(t10);

          int16_t dr100 = (int16_t)(target_roll_deg * 100.0f);
          int16_t dp100 = (int16_t)(target_pitch_deg * 100.0f);
          int16_t dy100 = (int16_t)(g_ctl.yaw_target_deg * 100.0f);
          UartComm_SendTargetRpyPacket(dr100, dp100, dy100);
        #endif
      }
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CRC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CRC_Init(void)
{

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
  hcrc.Instance = CRC;
  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 41175;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_ENABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 3999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3) {
    g_control_ticks++;
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
