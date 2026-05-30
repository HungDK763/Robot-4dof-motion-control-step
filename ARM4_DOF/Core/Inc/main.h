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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define STEP_EN_1_Pin GPIO_PIN_13
#define STEP_EN_1_GPIO_Port GPIOC
#define STEP_PULSE_3_Pin GPIO_PIN_14
#define STEP_PULSE_3_GPIO_Port GPIOC
#define STEP_DIR_3_Pin GPIO_PIN_15
#define STEP_DIR_3_GPIO_Port GPIOC
#define STEP_PULSE_1_Pin GPIO_PIN_0
#define STEP_PULSE_1_GPIO_Port GPIOC
#define STEP_PULSE_2_Pin GPIO_PIN_2
#define STEP_PULSE_2_GPIO_Port GPIOC
#define cb_Pin GPIO_PIN_0
#define cb_GPIO_Port GPIOA
#define EndStop4_Pin GPIO_PIN_1
#define EndStop4_GPIO_Port GPIOA
#define SERVO_Pin GPIO_PIN_3
#define SERVO_GPIO_Port GPIOA
#define button2_Pin GPIO_PIN_0
#define button2_GPIO_Port GPIOB
#define STEP_DIR_1_Pin GPIO_PIN_2
#define STEP_DIR_1_GPIO_Port GPIOB
#define button3_Pin GPIO_PIN_11
#define button3_GPIO_Port GPIOB
#define STEP_EN_2_Pin GPIO_PIN_12
#define STEP_EN_2_GPIO_Port GPIOB
#define EndStop3_Pin GPIO_PIN_6
#define EndStop3_GPIO_Port GPIOC
#define STEP_CS_1_Pin GPIO_PIN_7
#define STEP_CS_1_GPIO_Port GPIOC
#define Led_Pin GPIO_PIN_8
#define Led_GPIO_Port GPIOC
#define EndStop2_Pin GPIO_PIN_11
#define EndStop2_GPIO_Port GPIOA
#define EndStop1_Pin GPIO_PIN_12
#define EndStop1_GPIO_Port GPIOA
#define button1_Pin GPIO_PIN_10
#define button1_GPIO_Port GPIOC
#define STEP_CS_4_Pin GPIO_PIN_11
#define STEP_CS_4_GPIO_Port GPIOC
#define STEP_CS_3_Pin GPIO_PIN_12
#define STEP_CS_3_GPIO_Port GPIOC
#define STEP_CS_2_Pin GPIO_PIN_2
#define STEP_CS_2_GPIO_Port GPIOD
#define STEP_DIR_4_Pin GPIO_PIN_3
#define STEP_DIR_4_GPIO_Port GPIOB
#define STEP_PULSE_4_Pin GPIO_PIN_4
#define STEP_PULSE_4_GPIO_Port GPIOB
#define STEP_EN_4_Pin GPIO_PIN_5
#define STEP_EN_4_GPIO_Port GPIOB
#define STEP_EN_3_Pin GPIO_PIN_8
#define STEP_EN_3_GPIO_Port GPIOB
#define STEP_DIR_2_Pin GPIO_PIN_9
#define STEP_DIR_2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
