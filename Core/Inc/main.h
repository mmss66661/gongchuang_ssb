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
#if defined(STM32F103xE)
#include "stm32f1xx_hal.h"
#else
#include "stm32f4xx_hal.h"
#endif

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

/* USER CODE BEGIN Private defines */
/* 两块鹿小班板背面朝上、USB 在左，H2 靠板边横排从左数第 11～18 孔。 */
#define K1_Pin                 GPIO_PIN_15
#define K1_GPIO_Port           GPIOE
#define K2_Pin                 GPIO_PIN_13
#define K2_GPIO_Port           GPIOE
#define K3_Pin                 GPIO_PIN_11
#define K3_GPIO_Port           GPIOE
#define K4_Pin                 GPIO_PIN_9
#define K4_GPIO_Port           GPIOE
#define K5_Pin                 GPIO_PIN_8
#define K5_GPIO_Port           GPIOE
#define K6_Pin                 GPIO_PIN_1
#define K6_GPIO_Port           GPIOG
#define K7_Pin                 GPIO_PIN_15
#define K7_GPIO_Port           GPIOF
#define K8_Pin                 GPIO_PIN_11
#define K8_GPIO_Port           GPIOF

#define LED_Pin                         GPIO_PIN_13
#define LED_GPIO_Port                   GPIOC
#define LED_ON_STATE                    GPIO_PIN_RESET
#define LED_OFF_STATE                   GPIO_PIN_SET

#define BUTTON_DEBOUNCE_MS              20u

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
