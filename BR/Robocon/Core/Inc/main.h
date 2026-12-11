/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f7xx_hal.h"
extern TIM_HandleTypeDef htim5;

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define Earth_LIFT_Coil_A_Pin GPIO_PIN_2
#define Earth_LIFT_Coil_A_GPIO_Port GPIOE
#define Earth_LIFT_Coil_B_Pin GPIO_PIN_3
#define Earth_LIFT_Coil_B_GPIO_Port GPIOE
#define STEP1_Pin GPIO_PIN_4
#define STEP1_GPIO_Port GPIOE
#define DIR1_Pin GPIO_PIN_5
#define DIR1_GPIO_Port GPIOE
#define ENA1_Pin GPIO_PIN_6
#define ENA1_GPIO_Port GPIOE
#define Start_Switch_Pin GPIO_PIN_13
#define Start_Switch_GPIO_Port GPIOC
#define E_Stop_Feedback_2_Pin GPIO_PIN_15
#define E_Stop_Feedback_2_GPIO_Port GPIOC
#define Earth_GRIP_HOME_Pin GPIO_PIN_14
#define Earth_GRIP_HOME_GPIO_Port GPIOF
#define Earth_GRIP_EXTEND_Pin GPIO_PIN_1
#define Earth_GRIP_EXTEND_GPIO_Port GPIOF
#define Earth_LIFT_HOME_Pin GPIO_PIN_2
#define Earth_LIFT_HOME_GPIO_Port GPIOF
#define Earth_LIFT_EXTEND_Pin GPIO_PIN_3
#define Earth_LIFT_EXTEND_GPIO_Port GPIOF
#define Earth_EXTEND_HOME_Pin GPIO_PIN_4
#define Earth_EXTEND_HOME_GPIO_Port GPIOF
#define Earth_EXTEND_EXTEND_Pin GPIO_PIN_5
#define Earth_EXTEND_EXTEND_GPIO_Port GPIOF
#define Sky_GRIP_HOME_Pin GPIO_PIN_6
#define Sky_GRIP_HOME_GPIO_Port GPIOF
#define Sky_GRIP_EXTEND_Pin GPIO_PIN_7
#define Sky_GRIP_EXTEND_GPIO_Port GPIOF
#define Lift_1_TOP_Pin GPIO_PIN_8
#define Lift_1_TOP_GPIO_Port GPIOF
#define Lift_1_BOTTOM_Pin GPIO_PIN_9
#define Lift_1_BOTTOM_GPIO_Port GPIOF
#define Lift_2_TOP_Pin GPIO_PIN_10
#define Lift_2_TOP_GPIO_Port GPIOF
#define HC_SR04_TRIG_Pin GPIO_PIN_2
#define HC_SR04_TRIG_GPIO_Port GPIOC
#define HC_SR04_ECHO_Pin GPIO_PIN_3
#define HC_SR04_ECHO_GPIO_Port GPIOC
#define Pressure_Switch_Pin GPIO_PIN_0
#define Pressure_Switch_GPIO_Port GPIOB
#define Status_LED_1_Pin GPIO_PIN_4
#define Status_LED_1_GPIO_Port GPIOA
#define Fault_LED_Pin GPIO_PIN_5
#define Fault_LED_GPIO_Port GPIOA
#define Safety_Feedback_Pin GPIO_PIN_6
#define Safety_Feedback_GPIO_Port GPIOA
#define Sky_LIFT_Coil_B_Pin GPIO_PIN_1
#define Sky_LIFT_Coil_B_GPIO_Port GPIOB
#define Sky_EXTEND_Coil_A_Pin GPIO_PIN_2
#define Sky_EXTEND_Coil_A_GPIO_Port GPIOB
#define Lift_2_BOTTOM_Pin GPIO_PIN_11
#define Lift_2_BOTTOM_GPIO_Port GPIOF
#define Sky_Flip_Limit_A_Pin GPIO_PIN_12
#define Sky_Flip_Limit_A_GPIO_Port GPIOF
#define Sky_Flip_Limit_B_Pin GPIO_PIN_13
#define Sky_Flip_Limit_B_GPIO_Port GPIOF
#define Sky_LIFT_HOME_Pin GPIO_PIN_0
#define Sky_LIFT_HOME_GPIO_Port GPIOG
#define Sky_LIFT_EXTEND_Pin GPIO_PIN_1
#define Sky_LIFT_EXTEND_GPIO_Port GPIOG
#define STEP2_Pin GPIO_PIN_7
#define STEP2_GPIO_Port GPIOE
#define DIR2_Pin GPIO_PIN_8
#define DIR2_GPIO_Port GPIOE
#define ENA2_Pin GPIO_PIN_9
#define ENA2_GPIO_Port GPIOE
#define Earth_EXTEND_Coil_A_Pin GPIO_PIN_10
#define Earth_EXTEND_Coil_A_GPIO_Port GPIOE
#define Earth_EXTEND_Coil_B_Pin GPIO_PIN_11
#define Earth_EXTEND_Coil_B_GPIO_Port GPIOE
#define Sky_GRIP_Coil_A_Pin GPIO_PIN_12
#define Sky_GRIP_Coil_A_GPIO_Port GPIOE
#define Sky_GRIP_Coil_B_Pin GPIO_PIN_14
#define Sky_GRIP_Coil_B_GPIO_Port GPIOE
#define Sky_LIFT_Coil_A_Pin GPIO_PIN_15
#define Sky_LIFT_Coil_A_GPIO_Port GPIOE
#define Sky_EXTEND_Coil_B_Pin GPIO_PIN_10
#define Sky_EXTEND_Coil_B_GPIO_Port GPIOB
#define Mustika_GRIP_Coil_B_Pin GPIO_PIN_12
#define Mustika_GRIP_Coil_B_GPIO_Port GPIOB
#define Mustika_GRIP_Coil_A_Pin GPIO_PIN_11
#define Mustika_GRIP_Coil_A_GPIO_Port GPIOB
#define Hoverboard_Rear_TX_Pin GPIO_PIN_8
#define Hoverboard_Rear_TX_GPIO_Port GPIOD
#define Hoverboard_Rear_RX_Pin GPIO_PIN_9
#define Hoverboard_Rear_RX_GPIO_Port GPIOD
#define Mustika_LIFT_Coil_A_Pin GPIO_PIN_10
#define Mustika_LIFT_Coil_A_GPIO_Port GPIOD
#define Mustika_LIFT_Coil_B_Pin GPIO_PIN_11
#define Mustika_LIFT_Coil_B_GPIO_Port GPIOD
#define Hoverboard_Front_Fault_Pin GPIO_PIN_14
#define Hoverboard_Front_Fault_GPIO_Port GPIOD
#define Hoverboard_Rear_Fault_Pin GPIO_PIN_15
#define Hoverboard_Rear_Fault_GPIO_Port GPIOD
#define Sky_EXTEND_HOME_Pin GPIO_PIN_2
#define Sky_EXTEND_HOME_GPIO_Port GPIOG
#define Sky_EXTEND_EXTEND_Pin GPIO_PIN_3
#define Sky_EXTEND_EXTEND_GPIO_Port GPIOG
#define Mustika_GRIP_HOME_Pin GPIO_PIN_4
#define Mustika_GRIP_HOME_GPIO_Port GPIOG
#define Mustika_GRIP_EXTEND_Pin GPIO_PIN_5
#define Mustika_GRIP_EXTEND_GPIO_Port GPIOG
#define Mustika_LIFT_HOME_Pin GPIO_PIN_6
#define Mustika_LIFT_HOME_GPIO_Port GPIOG
#define Mustika_LIFT_EXTEND_Pin GPIO_PIN_7
#define Mustika_LIFT_EXTEND_GPIO_Port GPIOG
#define Mustika_EXTEND_HOME_Pin GPIO_PIN_8
#define Mustika_EXTEND_HOME_GPIO_Port GPIOG
#define Lift_1_A_Pin GPIO_PIN_8
#define Lift_1_A_GPIO_Port GPIOC
#define Lift_1_B_Pin GPIO_PIN_9
#define Lift_1_B_GPIO_Port GPIOC
#define Earth_Object_Sensor_Pin GPIO_PIN_8
#define Earth_Object_Sensor_GPIO_Port GPIOA
#define Hoverboard_Front_TX_Pin GPIO_PIN_9
#define Hoverboard_Front_TX_GPIO_Port GPIOA
#define Hoverboard_Front_RX_Pin GPIO_PIN_10
#define Hoverboard_Front_RX_GPIO_Port GPIOA
#define Sky_Object_Sensor_Pin GPIO_PIN_11
#define Sky_Object_Sensor_GPIO_Port GPIOA
#define Mustika_Object_Sensor_Pin GPIO_PIN_12
#define Mustika_Object_Sensor_GPIO_Port GPIOA
#define Lift_2_A_Pin GPIO_PIN_10
#define Lift_2_A_GPIO_Port GPIOC
#define Lift_2_B_Pin GPIO_PIN_11
#define Lift_2_B_GPIO_Port GPIOC
#define Sky_Flip_A_Pin GPIO_PIN_12
#define Sky_Flip_A_GPIO_Port GPIOC
#define Sky_Flip_IN1_Pin GPIO_PIN_0
#define Sky_Flip_IN1_GPIO_Port GPIOD
#define Sky_Flip_IN2_Pin GPIO_PIN_1
#define Sky_Flip_IN2_GPIO_Port GPIOD
#define Lift_Brake_Release_1_Pin GPIO_PIN_2
#define Lift_Brake_Release_1_GPIO_Port GPIOD
#define Lift_Brake_Release_2_Pin GPIO_PIN_3
#define Lift_Brake_Release_2_GPIO_Port GPIOD
#define Buzzer_Pin GPIO_PIN_4
#define Buzzer_GPIO_Port GPIOD
#define Radio_RX_Pin GPIO_PIN_6
#define Radio_RX_GPIO_Port GPIOD
#define Sky_Flip_B_Pin GPIO_PIN_7
#define Sky_Flip_B_GPIO_Port GPIOD
#define Mustika_EXTEND_EXTEND_Pin GPIO_PIN_9
#define Mustika_EXTEND_EXTEND_GPIO_Port GPIOG
#define Safety_Enable_Pin GPIO_PIN_12
#define Safety_Enable_GPIO_Port GPIOG
#define Mustika_EXTEND_Coil_A_Pin GPIO_PIN_14
#define Mustika_EXTEND_Coil_A_GPIO_Port GPIOG
#define Mustika_EXTEND_Coil_B_Pin GPIO_PIN_15
#define Mustika_EXTEND_Coil_B_GPIO_Port GPIOG
#define Object_Sensor_4_Pin GPIO_PIN_6
#define Object_Sensor_4_GPIO_Port GPIOB
#define Earth_GRIP_Coil_A_Pin GPIO_PIN_0
#define Earth_GRIP_Coil_A_GPIO_Port GPIOE
#define Earth_GRIP_Coil_B_Pin GPIO_PIN_1
#define Earth_GRIP_Coil_B_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
