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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define B3_Pin GPIO_PIN_0
#define B3_GPIO_Port GPIOA
#define A3_Pin GPIO_PIN_1
#define A3_GPIO_Port GPIOA
#define Servo_Pin GPIO_PIN_2
#define Servo_GPIO_Port GPIOA
#define CS2_Pin GPIO_PIN_3
#define CS2_GPIO_Port GPIOA
#define CS1_Pin GPIO_PIN_4
#define CS1_GPIO_Port GPIOA
#define S5_Pin GPIO_PIN_4
#define S5_GPIO_Port GPIOC
#define S4_Pin GPIO_PIN_5
#define S4_GPIO_Port GPIOC
#define S3_Pin GPIO_PIN_0
#define S3_GPIO_Port GPIOB
#define S2_Pin GPIO_PIN_1
#define S2_GPIO_Port GPIOB
#define S1_Pin GPIO_PIN_2
#define S1_GPIO_Port GPIOB
#define M3_IN1_Pin GPIO_PIN_10
#define M3_IN1_GPIO_Port GPIOB
#define M3_IN2_Pin GPIO_PIN_11
#define M3_IN2_GPIO_Port GPIOB
#define RGB_Pin GPIO_PIN_15
#define RGB_GPIO_Port GPIOB
#define M2_IN1_Pin GPIO_PIN_6
#define M2_IN1_GPIO_Port GPIOC
#define M2_IN2_Pin GPIO_PIN_7
#define M2_IN2_GPIO_Port GPIOC
#define M1_IN1_Pin GPIO_PIN_8
#define M1_IN1_GPIO_Port GPIOC
#define M1_IN2_Pin GPIO_PIN_9
#define M1_IN2_GPIO_Port GPIOC
#define B1_Pin GPIO_PIN_8
#define B1_GPIO_Port GPIOA
#define A1_Pin GPIO_PIN_9
#define A1_GPIO_Port GPIOA
#define M4_IN1_Pin GPIO_PIN_15
#define M4_IN1_GPIO_Port GPIOA
#define M4_IN2_Pin GPIO_PIN_3
#define M4_IN2_GPIO_Port GPIOB
#define B2_Pin GPIO_PIN_4
#define B2_GPIO_Port GPIOB
#define A2_Pin GPIO_PIN_5
#define A2_GPIO_Port GPIOB
#define B4_Pin GPIO_PIN_6
#define B4_GPIO_Port GPIOB
#define A4_Pin GPIO_PIN_7
#define A4_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
