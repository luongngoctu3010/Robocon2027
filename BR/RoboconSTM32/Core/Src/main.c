/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "lwip.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "uart_manager.h"
#include "earth_sequence.h"
#include "protocol.h"
#include "io_manager.h"
#include "encoder.h"
#include "hcsr04.h"
#include "bno08x.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include <stdio.h>
#include <string.h>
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
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim12;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM8_Init(void);
static void MX_TIM12_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Standalone bench endpoint. No strategy, actuators, or stepper sequencing. */
#define WHEEL_TEST_CONTROL_PORT 5005U
#define WHEEL_TEST_STATUS_PORT  5002U
#define WHEEL_TEST_MAX_MM_S     60
#define WHEEL_TEST_MAX_MRAD_S   300
#define WHEEL_TEST_TIMEOUT_MS   300U

static struct udp_pcb *wheel_test_pcb;
static ip_addr_t wheel_test_status_address;
static uint8_t wheel_test_motion_active;
static uint32_t wheel_test_last_motion_tick;
static uint32_t wheel_test_sequence;

static void WheelTest_SendStatus(const ip_addr_t *address, const char *message);

/* Earth commands are explicit bench actions. Outputs hold the last selection
 * after completion. STOP or a lost heartbeat de-energizes all four coils. */
static Earth_Sequence earth_sequence;
static uint32_t earth_last_heartbeat_ms;
static uint8_t camera_pwm_started;
#define EARTH_HEARTBEAT_MS 1000U
#define EARTH_COILS (Earth_GRIP_Coil_A_Pin | Earth_GRIP_Coil_B_Pin | \
                     Earth_LIFT_Coil_A_Pin | Earth_LIFT_Coil_B_Pin)

static void Earth_SetOutputs(uint8_t mask)
{
  /* Break before make. Never energize opposing coils together. */
  HAL_GPIO_WritePin(GPIOE, EARTH_COILS, GPIO_PIN_RESET);
  if (mask != 0U) HAL_GPIO_WritePin(GPIOE, mask, GPIO_PIN_SET);
}

static void Earth_Abort(void)
{
  Earth_SetOutputs(0U);
  Earth_SequenceAbort(&earth_sequence);
}

static void Earth_SendStatus(const ip_addr_t *address)
{
  const char *op = earth_sequence.operation == EARTH_PICK ? "PICK" :
                   earth_sequence.operation == EARTH_PLACE ? "PLACE" :
                   earth_sequence.operation == EARTH_PREP ? "PREP" :
                   earth_sequence.operation == EARTH_GRAB ? "GRAB" : "IDLE";
  char status[48];
  (void)snprintf(status, sizeof(status), "EARTH_%s:%s:%u",
                 earth_sequence.busy ? "BUSY" :
                 earth_sequence.operation == EARTH_IDLE ? "IDLE" : "DONE",
                 op, (unsigned)earth_sequence.step);
  WheelTest_SendStatus(address, status);
}

static void Earth_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t result;
  if (!earth_sequence.busy) return;
  if ((uint32_t)(now - earth_last_heartbeat_ms) >= EARTH_HEARTBEAT_MS) {
    Earth_Abort();
    WheelTest_SendStatus(&wheel_test_status_address, "EARTH_ABORTED:TIMEOUT");
    return;
  }
  result = Earth_SequenceTick(&earth_sequence, now);
  if (result == 1U)
    Earth_SetOutputs(Earth_SequenceMask(earth_sequence.operation, earth_sequence.step));
  else if (result == 2U)
    Earth_SendStatus(&wheel_test_status_address);
}

static void WheelTest_SendStatus(const ip_addr_t *address, const char *message)
{
  struct pbuf *packet;
  u16_t length;
  if ((address == NULL) || (message == NULL) || (wheel_test_pcb == NULL)) return;
  length = (u16_t)strlen(message);
  packet = pbuf_alloc(PBUF_TRANSPORT, length, PBUF_RAM);
  if (packet == NULL) return;
  if (pbuf_take(packet, message, length) == ERR_OK)
    (void)udp_sendto(wheel_test_pcb, packet, address, WHEEL_TEST_STATUS_PORT);
  pbuf_free(packet);
}

static void WheelTest_DriveStop(const ip_addr_t *address)
{
  HAL_StatusTypeDef result = UART_Manager_SendMotion(0, 0);
  wheel_test_motion_active = 0U;
  HAL_GPIO_WritePin(Status_LED_1_GPIO_Port, Status_LED_1_Pin, GPIO_PIN_RESET);
  WheelTest_SendStatus(address, result == HAL_OK ? "DRIVE_STOP_APPLIED" : "FAULT:UART_TX");
}

static void WheelTest_Stop(const ip_addr_t *address)
{
  (void)UART_Manager_SendMotion(0, 0);
  wheel_test_motion_active = 0U;
  Earth_Abort();
  HAL_GPIO_WritePin(Status_LED_1_GPIO_Port, Status_LED_1_Pin, GPIO_PIN_RESET);
  WheelTest_SendStatus(address, "STOP_APPLIED");
}

static uint16_t WheelTest_RawMask(const IO_Signal *signals, size_t count)
{
  size_t index;
  uint16_t mask = 0U;
  for (index = 0U; index < count && index < 16U; ++index)
  {
    if (IO_Read(signals[index]) == GPIO_PIN_SET)
      mask |= (uint16_t)(1U << index);
  }
  return mask;
}

static void WheelTest_SendSensors(const ip_addr_t *address)
{
  static const IO_Signal limit_inputs[] = {
    IO_EARTH_GRIP_HOME, IO_EARTH_GRIP_EXTEND,
    IO_EARTH_LIFT_HOME, IO_EARTH_LIFT_EXTEND,
    IO_SKY_GRIP_HOME, IO_SKY_GRIP_EXTEND,
    IO_SKY_LIFT_HOME, IO_SKY_LIFT_EXTEND,
    IO_MUSTIKA_GRIP_HOME, IO_MUSTIKA_GRIP_EXTEND,
    IO_MUSTIKA_LIFT_HOME, IO_MUSTIKA_LIFT_EXTEND,
    IO_LIFT1_BOTTOM, IO_LIFT1_TOP, IO_LIFT2_BOTTOM, IO_LIFT2_TOP
  };
  static const IO_Signal safety_inputs[] = {
    IO_ESTOP_FEEDBACK1, IO_ESTOP_FEEDBACK2, IO_SAFETY_FEEDBACK
  };
  int32_t enc[4];
  uint16_t yaw = 0U, range_cm = 0U;
  int16_t yaw_rate = 0;
  uint8_t yaw_valid, gyro_valid;
  uint8_t range_valid;
  uint16_t limit_raw;
  uint16_t safety_raw;
  char response[220];

  Encoder_Update();
  enc[0] = Encoder_GetCount(ENCODER_FRONT_LEFT);
  enc[1] = Encoder_GetCount(ENCODER_FRONT_RIGHT);
  enc[2] = Encoder_GetCount(ENCODER_REAR_LEFT);
  enc[3] = Encoder_GetCount(ENCODER_REAR_RIGHT);
  yaw_valid = BNO08x_GetYawCentideg(&yaw);
  gyro_valid = BNO08x_GetYawRateMradS(&yaw_rate);
  range_valid = HCSR04_GetLatestSample(&range_cm, HAL_GetTick(), 300U);
  limit_raw = WheelTest_RawMask(limit_inputs,
                                sizeof(limit_inputs) / sizeof(limit_inputs[0]));
  safety_raw = WheelTest_RawMask(safety_inputs,
                                 sizeof(safety_inputs) / sizeof(safety_inputs[0]));

  (void)snprintf(response, sizeof(response),
      "SENSORS:ENC=%ld,%ld,%ld,%ld;YAW=%u,%u;GYRO=%d,%u;RANGE=%u,%u;LIMIT_RAW=%04X;OBJECT_RAW=NA;ESTOP_RAW=%X",
      (long)enc[0], (long)enc[1], (long)enc[2], (long)enc[3],
      (unsigned)yaw, (unsigned)yaw_valid, (int)yaw_rate, (unsigned)gyro_valid,
      (unsigned)range_cm, (unsigned)range_valid, (unsigned)limit_raw,
      (unsigned)safety_raw);
  WheelTest_SendStatus(address, response);
}

static void WheelTest_Receive(void *argument, struct udp_pcb *pcb,
                              struct pbuf *packet, const ip_addr_t *address,
                              u16_t source_port)
{
  uint8_t data[16];
  Robot_MotionCommand motion;
  int16_t hoverboard_speed, hoverboard_steer;
  u16_t length;
  char status[48];
  (void)argument;
  (void)pcb;
  (void)source_port;

  if (packet == NULL) return;
  if (address == NULL) { pbuf_free(packet); return; }
  ip_addr_copy(wheel_test_status_address, *address);

  length = packet->tot_len;
  if ((length == 7U) &&
      (pbuf_copy_partial(packet, data, 7U, 0U) == 7U) &&
      (memcmp(data, "SENSORS", 7U) == 0))
  {
    WheelTest_SendSensors(address);
    pbuf_free(packet);
    return;
  }

  if ((length == 4U) &&
      (pbuf_copy_partial(packet, data, 4U, 0U) == 4U) &&
      (memcmp(data, "STOP", 4U) == 0))
  {
    WheelTest_Stop(address);
    pbuf_free(packet);
    return;
  }

  /* Explicit camera command only. Pulse width must be calibrated on the robot. */
  if (length == 11U &&
      pbuf_copy_partial(packet, data, length, 0U) == length &&
      memcmp(data, "CAM_US:", 7U) == 0) {
    uint16_t pulse = 0U;
    unsigned i;
    for (i = 7U; i < 11U && data[i] >= '0' && data[i] <= '9'; ++i)
      pulse = (uint16_t)(pulse * 10U + data[i] - '0');
    if (i == 11U && pulse >= 1000U && pulse <= 2000U && !wheel_test_motion_active) {
      if (!camera_pwm_started) {
        MX_TIM12_Init();
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, pulse);
        if (HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2) == HAL_OK)
          camera_pwm_started = 1U;
      } else {
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, pulse);
      }
      WheelTest_SendStatus(address, camera_pwm_started ? "CAM_APPLIED" : "CAM_FAULT");
    } else WheelTest_SendStatus(address, "CAM_REJECTED");
    pbuf_free(packet);
    return;
  }

  if ((length == 10U) &&
      pbuf_copy_partial(packet, data, length, 0U) == length &&
      memcmp(data, "DRIVE_STOP", 10U) == 0) {
    WheelTest_DriveStop(address);
    pbuf_free(packet);
    return;
  }

  if ((length == 12U || length == 10U || length == 11U) &&
      pbuf_copy_partial(packet, data, length, 0U) == length)
  {
    Earth_Operation op = EARTH_IDLE;
    if (length == 12U && memcmp(data, "EARTH_STATUS", 12U) == 0) {
      earth_last_heartbeat_ms = HAL_GetTick();
      Earth_SendStatus(address);
      pbuf_free(packet);
      return;
    }
    if (length == 10U && memcmp(data, "EARTH_PICK", 10U) == 0) op = EARTH_PICK;
    if (length == 11U && memcmp(data, "EARTH_PLACE", 11U) == 0) op = EARTH_PLACE;
    if (length == 10U && memcmp(data, "EARTH_PREP", 10U) == 0) op = EARTH_PREP;
    if (length == 10U && memcmp(data, "EARTH_GRAB", 10U) == 0) op = EARTH_GRAB;
    if (op != EARTH_IDLE) {
      if (wheel_test_motion_active || !Earth_SequenceStart(&earth_sequence, op, HAL_GetTick()))
        WheelTest_SendStatus(address, "EARTH_REJECTED:BUSY");
      else {
        earth_last_heartbeat_ms = HAL_GetTick();
        Earth_SetOutputs(Earth_SequenceMask(op, 0U));
        Earth_SendStatus(address);
      }
      pbuf_free(packet);
      return;
    }
  }

  if ((length != 8U) ||
      (pbuf_copy_partial(packet, data, 8U, 0U) != 8U) ||
      (Protocol_ParseMotion(data, 8U, &motion) == 0U) ||
      (motion.angular_mrad_s < -WHEEL_TEST_MAX_MRAD_S) ||
      (motion.angular_mrad_s > WHEEL_TEST_MAX_MRAD_S) ||
      (motion.linear_mm_s < -WHEEL_TEST_MAX_MM_S) ||
      (motion.linear_mm_s > WHEEL_TEST_MAX_MM_S))
  {
    (void)UART_Manager_SendMotion(0, 0);
    wheel_test_motion_active = 0U;
    WheelTest_SendStatus(address, "BENCH_REJECTED:SPEED_LIMIT");
    pbuf_free(packet);
    return;
  }

  if ((motion.linear_mm_s == 0) && (motion.angular_mrad_s == 0))
  {
    WheelTest_Stop(address);
    pbuf_free(packet);
    return;
  }

  if (earth_sequence.busy) {
    WheelTest_SendStatus(address, "BENCH_REJECTED:EARTH_BUSY");
    pbuf_free(packet);
    return;
  }

  hoverboard_speed = (int16_t)(((int32_t)motion.linear_mm_s * 1000) /
                               ROBOT_LINEAR_LIMIT_MM_S);
  hoverboard_steer = (int16_t)(((int32_t)motion.angular_mrad_s * 1000) /
                               ROBOT_ANGULAR_LIMIT_MRAD_S);
  if (UART_Manager_SendMotion(hoverboard_steer, hoverboard_speed) != HAL_OK)
  {
    (void)UART_Manager_SendMotion(0, 0);
    wheel_test_motion_active = 0U;
    WheelTest_SendStatus(address, "FAULT:UART_TX");
    pbuf_free(packet);
    return;
  }

  wheel_test_motion_active = 1U;
  wheel_test_last_motion_tick = HAL_GetTick();
  HAL_GPIO_WritePin(Status_LED_1_GPIO_Port, Status_LED_1_Pin, GPIO_PIN_SET);
  ++wheel_test_sequence;
  (void)snprintf(status, sizeof(status), "MOTION_APPLIED:%lu",
                 (unsigned long)wheel_test_sequence);
  WheelTest_SendStatus(address, status);
  pbuf_free(packet);
}

static err_t WheelTest_UDP_Init(void)
{
  wheel_test_pcb = udp_new_ip_type(IPADDR_TYPE_V4);
  if (wheel_test_pcb == NULL) return ERR_MEM;
  if (udp_bind(wheel_test_pcb, IP_ADDR_ANY, WHEEL_TEST_CONTROL_PORT) != ERR_OK)
  {
    udp_remove(wheel_test_pcb);
    wheel_test_pcb = NULL;
    return ERR_USE;
  }
  udp_recv(wheel_test_pcb, WheelTest_Receive, NULL);
  return ERR_OK;
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  MPU_Config();
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  (void)UART_Manager_SendMotion(0, 0);
  MX_LWIP_Init();
  IO_Manager_Init();
  Encoder_Init();
  HCSR04_Init();
  HCSR04_SetEnabled(1U);
  BNO08x_Init();
  if (WheelTest_UDP_Init() != ERR_OK) Error_Handler();

  while (1)
  {
    MX_LWIP_Process();
    Encoder_Update();
    HCSR04_Task();
    BNO08x_Task();
    Earth_Task();
    if ((wheel_test_motion_active != 0U) &&
        ((uint32_t)(HAL_GetTick() - wheel_test_last_motion_tick) >=
         WHEEL_TEST_TIMEOUT_MS))
      WheelTest_DriveStop(&wheel_test_status_address);
    HAL_Delay(1U);
  }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 216;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK)
  {
    Error_Handler();
  }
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
  hi2c1.Init.Timing = 0x20404768;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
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
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim8, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */

}

/**
  * @brief TIM12 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM12_Init(void)
{

  /* USER CODE BEGIN TIM12_Init 0 */

  /* USER CODE END TIM12_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM12_Init 1 */

  /* USER CODE END TIM12_Init 1 */
  htim12.Instance = TIM12;
  htim12.Init.Prescaler = 107;
  htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim12.Init.Period = 19999;
  htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim12) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM12_Init 2 */

  /* USER CODE END TIM12_Init 2 */
  HAL_TIM_MspPostInit(&htim12);

}

/**
  * @brief TIM5 Initialization Function for the Sky MG995 on PA0/TIM5_CH1
  * @retval None
  */
static void MX_TIM5_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 107;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 19999;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK) Error_Handler();
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
    Error_Handler();
  HAL_TIM_MspPostInit(&htim5);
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
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /* Release the BNO08x active-low reset on the PCB IMU_RST net. */
  HAL_GPIO_WritePin(BNO08X_RST_GPIO_Port, BNO08X_RST_Pin, GPIO_PIN_SET);

  /* Put every used GPIO output in its safe inactive state before enabling it. */
  HAL_GPIO_WritePin(GPIOE,
                    Earth_GRIP_Coil_A_Pin | Earth_GRIP_Coil_B_Pin |
                    Earth_LIFT_Coil_A_Pin | Earth_LIFT_Coil_B_Pin |
                    Sky_GRIP_Coil_A_Pin | Sky_GRIP_Coil_B_Pin |
                    Sky_LIFT_Coil_A_Pin | STEP1_Pin | DIR1_Pin |
                    STEP2_Pin | DIR2_Pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOE, ENA1_Pin | ENA2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB,
                    Sky_LIFT_Coil_B_Pin | Mustika_GRIP_Coil_A_Pin |
                    Mustika_GRIP_Coil_B_Pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD,
                    Mustika_LIFT_Coil_A_Pin | Mustika_LIFT_Coil_B_Pin |
                    Buzzer_Pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, HC_SR04_TRIG_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, Status_LED_1_Pin | Fault_LED_Pin, GPIO_PIN_RESET);

  /* Six 5/2 valves: twelve MOSFET logic outputs. */
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Pin = Earth_GRIP_Coil_A_Pin | Earth_GRIP_Coil_B_Pin |
                        Earth_LIFT_Coil_A_Pin | Earth_LIFT_Coil_B_Pin |
                        Sky_GRIP_Coil_A_Pin | Sky_GRIP_Coil_B_Pin |
                        Sky_LIFT_Coil_A_Pin;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = Sky_LIFT_Coil_B_Pin | Mustika_GRIP_Coil_A_Pin |
                        Mustika_GRIP_Coil_B_Pin;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = Mustika_LIFT_Coil_A_Pin | Mustika_LIFT_Coil_B_Pin |
                        Buzzer_Pin;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = BNO08X_RST_Pin;
  HAL_GPIO_Init(BNO08X_RST_GPIO_Port, &GPIO_InitStruct);

  /* Two TB6600 STEP/DIR/ENA groups. */
  GPIO_InitStruct.Pin = STEP1_Pin | DIR1_Pin | ENA1_Pin |
                        STEP2_Pin | DIR2_Pin | ENA2_Pin;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* HC-SR04 trigger and fault LED. */
  GPIO_InitStruct.Pin = HC_SR04_TRIG_Pin;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = Status_LED_1_Pin | Fault_LED_Pin;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* Cylinder end switches (12) plus the four body-lift end switches. */
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  /* NC switches are wired to GND: opening at the endpoint reads high. */
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Pin = Earth_GRIP_HOME_Pin | Earth_GRIP_EXTEND_Pin |
                        Earth_LIFT_HOME_Pin | Earth_LIFT_EXTEND_Pin |
                        Sky_GRIP_HOME_Pin | Sky_GRIP_EXTEND_Pin |
                        Lift_1_TOP_Pin | Lift_1_BOTTOM_Pin |
                        Lift_2_TOP_Pin | Lift_2_BOTTOM_Pin;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = Sky_LIFT_HOME_Pin | Sky_LIFT_EXTEND_Pin |
                        Mustika_GRIP_HOME_Pin | Mustika_GRIP_EXTEND_Pin |
                        Mustika_LIFT_HOME_Pin | Mustika_LIFT_EXTEND_Pin |
                        BNO08X_INT_Pin;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* HC-SR04 echo and retained hard-safety feedback inputs. */
  GPIO_InitStruct.Pin = HC_SR04_ECHO_Pin | E_Stop_Feedback_1_Pin |
                        E_Stop_Feedback_2_Pin;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = Safety_Feedback_Pin;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = Hoverboard_Front_Fault_Pin |
                        Hoverboard_Rear_Fault_Pin;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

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
