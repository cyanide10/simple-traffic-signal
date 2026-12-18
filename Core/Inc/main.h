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
#define LED_HEART_Pin GPIO_PIN_13
#define LED_HEART_GPIO_Port GPIOC
#define PED_BTN_Pin GPIO_PIN_0
#define PED_BTN_GPIO_Port GPIOA
#define SONAR_TRIG_Pin GPIO_PIN_1
#define SONAR_TRIG_GPIO_Port GPIOA
#define RAIL_BTN_Pin GPIO_PIN_3
#define RAIL_BTN_GPIO_Port GPIOA
#define PED_RED_Pin GPIO_PIN_4
#define PED_RED_GPIO_Port GPIOA
#define PED_WALK_Pin GPIO_PIN_5
#define PED_WALK_GPIO_Port GPIOA
#define SIDE_R_Pin GPIO_PIN_0
#define SIDE_R_GPIO_Port GPIOB
#define SIDE_Y_Pin GPIO_PIN_1
#define SIDE_Y_GPIO_Port GPIOB
#define SIDE_G_Pin GPIO_PIN_10
#define SIDE_G_GPIO_Port GPIOB
#define EMERG_BTN_Pin GPIO_PIN_11
#define EMERG_BTN_GPIO_Port GPIOB
#define MAIN_R_Pin GPIO_PIN_12
#define MAIN_R_GPIO_Port GPIOB
#define MAIN_Y_Pin GPIO_PIN_13
#define MAIN_Y_GPIO_Port GPIOB
#define MAIN_G_Pin GPIO_PIN_14
#define MAIN_G_GPIO_Port GPIOB
#define SONAR_ECHO_Pin GPIO_PIN_8
#define SONAR_ECHO_GPIO_Port GPIOB
#define DHT_DATA_Pin GPIO_PIN_9
#define DHT_DATA_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
