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
#include "stm32f4xx_hal.h"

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
#define digital_in_2_Pin GPIO_PIN_2
#define digital_in_2_GPIO_Port GPIOE
#define digital_in_3_Pin GPIO_PIN_3
#define digital_in_3_GPIO_Port GPIOE
#define digital_in_4_Pin GPIO_PIN_4
#define digital_in_4_GPIO_Port GPIOE
#define digital_in_5_Pin GPIO_PIN_5
#define digital_in_5_GPIO_Port GPIOE
#define digital_in_6_Pin GPIO_PIN_6
#define digital_in_6_GPIO_Port GPIOE
#define CurrentSig1_Pin GPIO_PIN_0
#define CurrentSig1_GPIO_Port GPIOC
#define CurrentSig2_Pin GPIO_PIN_1
#define CurrentSig2_GPIO_Port GPIOC
#define CurrentSig3_Pin GPIO_PIN_2
#define CurrentSig3_GPIO_Port GPIOC
#define CurrentSig4_Pin GPIO_PIN_3
#define CurrentSig4_GPIO_Port GPIOC
#define CurrentSig5_Pin GPIO_PIN_0
#define CurrentSig5_GPIO_Port GPIOA
#define CurrentSig6_Pin GPIO_PIN_1
#define CurrentSig6_GPIO_Port GPIOA
#define CurrentSig7_Pin GPIO_PIN_2
#define CurrentSig7_GPIO_Port GPIOA
#define CurrentSig8_Pin GPIO_PIN_3
#define CurrentSig8_GPIO_Port GPIOA
#define CurrentSig9_Pin GPIO_PIN_4
#define CurrentSig9_GPIO_Port GPIOA
#define CurrentSig10_Pin GPIO_PIN_5
#define CurrentSig10_GPIO_Port GPIOA
#define CurrentSig11_Pin GPIO_PIN_6
#define CurrentSig11_GPIO_Port GPIOA
#define CurrentSig12_Pin GPIO_PIN_7
#define CurrentSig12_GPIO_Port GPIOA
#define CurrentSig13_Pin GPIO_PIN_0
#define CurrentSig13_GPIO_Port GPIOB
#define CurrentSig14_Pin GPIO_PIN_1
#define CurrentSig14_GPIO_Port GPIOB
#define digital_in_7_Pin GPIO_PIN_10
#define digital_in_7_GPIO_Port GPIOE
#define digital_in_8_Pin GPIO_PIN_11
#define digital_in_8_GPIO_Port GPIOE
#define digital_in_9_Pin GPIO_PIN_12
#define digital_in_9_GPIO_Port GPIOE
#define digital_in_10_Pin GPIO_PIN_13
#define digital_in_10_GPIO_Port GPIOE
#define digital_in_11_Pin GPIO_PIN_14
#define digital_in_11_GPIO_Port GPIOE
#define digital_in_12_Pin GPIO_PIN_15
#define digital_in_12_GPIO_Port GPIOE
#define digital_in_13_Pin GPIO_PIN_10
#define digital_in_13_GPIO_Port GPIOB
#define digital_in_14_Pin GPIO_PIN_11
#define digital_in_14_GPIO_Port GPIOB
#define digital_out_14_Pin GPIO_PIN_15
#define digital_out_14_GPIO_Port GPIOB
#define digital_out_13_Pin GPIO_PIN_8
#define digital_out_13_GPIO_Port GPIOD
#define digital_out_12_Pin GPIO_PIN_9
#define digital_out_12_GPIO_Port GPIOD
#define digital_out_11_Pin GPIO_PIN_10
#define digital_out_11_GPIO_Port GPIOD
#define digital_out_10_Pin GPIO_PIN_11
#define digital_out_10_GPIO_Port GPIOD
#define digital_out_9_Pin GPIO_PIN_12
#define digital_out_9_GPIO_Port GPIOD
#define digital_out_8_Pin GPIO_PIN_13
#define digital_out_8_GPIO_Port GPIOD
#define digital_out_7_Pin GPIO_PIN_14
#define digital_out_7_GPIO_Port GPIOD
#define digital_out_6_Pin GPIO_PIN_15
#define digital_out_6_GPIO_Port GPIOD
#define digital_out_5_Pin GPIO_PIN_6
#define digital_out_5_GPIO_Port GPIOC
#define digital_out_4_Pin GPIO_PIN_7
#define digital_out_4_GPIO_Port GPIOC
#define digital_out_3_Pin GPIO_PIN_8
#define digital_out_3_GPIO_Port GPIOC
#define digital_out_2_Pin GPIO_PIN_9
#define digital_out_2_GPIO_Port GPIOC
#define digital_out_1_Pin GPIO_PIN_8
#define digital_out_1_GPIO_Port GPIOA
#define mode_Pin GPIO_PIN_7
#define mode_GPIO_Port GPIOB
#define digital_in_1_Pin GPIO_PIN_1
#define digital_in_1_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
