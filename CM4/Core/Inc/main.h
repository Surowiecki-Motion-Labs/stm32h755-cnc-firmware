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
#include "stm32h7xx_hal.h"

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
#define ENA_Pin GPIO_PIN_7
#define ENA_GPIO_Port GPIOE
#define X_STEP_Pin GPIO_PIN_8
#define X_STEP_GPIO_Port GPIOE
#define X_DIR_Pin GPIO_PIN_9
#define X_DIR_GPIO_Port GPIOE
#define Y_STEP_Pin GPIO_PIN_10
#define Y_STEP_GPIO_Port GPIOE
#define Y_DIR_Pin GPIO_PIN_11
#define Y_DIR_GPIO_Port GPIOE
#define Z_STEP_Pin GPIO_PIN_12
#define Z_STEP_GPIO_Port GPIOE
#define Z_DIR_Pin GPIO_PIN_13
#define Z_DIR_GPIO_Port GPIOE

/* Safety inputs (issue #12): active-low inputs with pull-up, GPIOE clock is
   enabled by MX_GPIO_Init(). Wire switches between the pin and GND (or use a
   safety relay for E-stop in the final machine). */
#define X_LIMIT_Pin GPIO_PIN_0
#define X_LIMIT_GPIO_Port GPIOE
#define Y_LIMIT_Pin GPIO_PIN_1
#define Y_LIMIT_GPIO_Port GPIOE
#define Z_LIMIT_Pin GPIO_PIN_2
#define Z_LIMIT_GPIO_Port GPIOE
#define ESTOP_Pin GPIO_PIN_3
#define ESTOP_GPIO_Port GPIOE
#define X_ALARM_Pin GPIO_PIN_4
#define X_ALARM_GPIO_Port GPIOE
#define Y_ALARM_Pin GPIO_PIN_5
#define Y_ALARM_GPIO_Port GPIOE
#define Z_ALARM_Pin GPIO_PIN_6
#define Z_ALARM_GPIO_Port GPIOE

/* Spindle hardware interface (issue #13): TIM3_CH1 PWM on PA6 -> 0..10 V
   converter, DIR on PE14, relay/ENA on PE15 (active high). */
#define SPINDLE_PWM_Pin GPIO_PIN_6
#define SPINDLE_PWM_GPIO_Port GPIOA
#define SPINDLE_DIR_Pin GPIO_PIN_14
#define SPINDLE_DIR_GPIO_Port GPIOE
#define SPINDLE_ENA_Pin GPIO_PIN_15
#define SPINDLE_ENA_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
