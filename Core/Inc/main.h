/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "stm32f1xx_hal.h"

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
#define SYSTEM_STATUS_LED_Pin GPIO_PIN_13
#define SYSTEM_STATUS_LED_GPIO_Port GPIOC
#define APPS_FAULT_LED_Pin GPIO_PIN_14
#define APPS_FAULT_LED_GPIO_Port GPIOC
#define BRAKE_FAULT_LED_Pin GPIO_PIN_15
#define BRAKE_FAULT_LED_GPIO_Port GPIOC
#define BRAKE_PRESSURE_Pin GPIO_PIN_1
#define BRAKE_PRESSURE_GPIO_Port GPIOA
#define APPS2_ADC_Pin GPIO_PIN_2
#define APPS2_ADC_GPIO_Port GPIOA
#define APPS1_ADC_Pin GPIO_PIN_3
#define APPS1_ADC_GPIO_Port GPIOA
#define IMD_OKHS_Pin GPIO_PIN_4
#define IMD_OKHS_GPIO_Port GPIOA
#define SPEAKER_SDZ_Pin GPIO_PIN_6
#define SPEAKER_SDZ_GPIO_Port GPIOA
#define RTD_BUZZER_T3C1_Pin GPIO_PIN_7
#define RTD_BUZZER_T3C1_GPIO_Port GPIOA
#define FAN_BATTERY_Pin GPIO_PIN_2
#define FAN_BATTERY_GPIO_Port GPIOB
#define FAN_MOTOR_Pin GPIO_PIN_10
#define FAN_MOTOR_GPIO_Port GPIOB
#define BRAKE_LIGHT_Pin GPIO_PIN_11
#define BRAKE_LIGHT_GPIO_Port GPIOB
#define DRIVE_ENABLE_Pin GPIO_PIN_12
#define DRIVE_ENABLE_GPIO_Port GPIOB
#define SDC_SENSE_Pin GPIO_PIN_13
#define SDC_SENSE_GPIO_Port GPIOB
#define RTD_BUTTON_Pin GPIO_PIN_14
#define RTD_BUTTON_GPIO_Port GPIOB
#define PUMP_RL_Pin GPIO_PIN_15
#define PUMP_RL_GPIO_Port GPIOB
#define IMD_PWM_IN_T2C1_Pin GPIO_PIN_15
#define IMD_PWM_IN_T2C1_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
