/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g4xx_hal.h"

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
void USB_CDC_RxHandler(uint8_t*, uint32_t);
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define KEY_Pin GPIO_PIN_13
#define KEY_GPIO_Port GPIOC
#define BatVolt_Pin GPIO_PIN_0
#define BatVolt_GPIO_Port GPIOA
#define Enc1B_Pin GPIO_PIN_1
#define Enc1B_GPIO_Port GPIOA
#define Enc2B_Pin GPIO_PIN_4
#define Enc2B_GPIO_Port GPIOA
#define Enc1A_Pin GPIO_PIN_5
#define Enc1A_GPIO_Port GPIOA
#define Enc2A_Pin GPIO_PIN_6
#define Enc2A_GPIO_Port GPIOA
#define SYNC_OUT_Pin GPIO_PIN_7
#define SYNC_OUT_GPIO_Port GPIOA
#define LED_Pin GPIO_PIN_6
#define LED_GPIO_Port GPIOC
#define M1In1_Pin GPIO_PIN_8
#define M1In1_GPIO_Port GPIOA
#define M1In2_Pin GPIO_PIN_9
#define M1In2_GPIO_Port GPIOA
#define M2In1_Pin GPIO_PIN_10
#define M2In1_GPIO_Port GPIOA
#define M3In1_Pin GPIO_PIN_15
#define M3In1_GPIO_Port GPIOA
#define Enc3A_Pin GPIO_PIN_6
#define Enc3A_GPIO_Port GPIOB
#define Enc3B_Pin GPIO_PIN_7
#define Enc3B_GPIO_Port GPIOB
#define M2In2_Pin GPIO_PIN_8
#define M2In2_GPIO_Port GPIOB
#define M3In2_Pin GPIO_PIN_9
#define M3In2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
