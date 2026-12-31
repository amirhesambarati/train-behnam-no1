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
#define battery_voltage_Pin GPIO_PIN_0
#define battery_voltage_GPIO_Port GPIOC
#define analog_joystick_2_x_Pin GPIO_PIN_1
#define analog_joystick_2_x_GPIO_Port GPIOC
#define analog_joystick_2_y_Pin GPIO_PIN_2
#define analog_joystick_2_y_GPIO_Port GPIOC
#define analog_joystick_1_x_Pin GPIO_PIN_3
#define analog_joystick_1_x_GPIO_Port GPIOC
#define analog_joystick_1_y_Pin GPIO_PIN_0
#define analog_joystick_1_y_GPIO_Port GPIOA
#define speed_analog_Pin GPIO_PIN_1
#define speed_analog_GPIO_Port GPIOA
#define rpm_analog_Pin GPIO_PIN_2
#define rpm_analog_GPIO_Port GPIOA
#define gas_feedback_2_Pin GPIO_PIN_3
#define gas_feedback_2_GPIO_Port GPIOA
#define gas_out_2_Pin GPIO_PIN_4
#define gas_out_2_GPIO_Port GPIOA
#define gas_out_1_Pin GPIO_PIN_5
#define gas_out_1_GPIO_Port GPIOA
#define gas_feedback_1_Pin GPIO_PIN_6
#define gas_feedback_1_GPIO_Port GPIOA
#define fuel_Pin GPIO_PIN_7
#define fuel_GPIO_Port GPIOA
#define pressure_analog_Pin GPIO_PIN_0
#define pressure_analog_GPIO_Port GPIOB
#define battery_current_Pin GPIO_PIN_1
#define battery_current_GPIO_Port GPIOB
#define switch_on_Pin GPIO_PIN_9
#define switch_on_GPIO_Port GPIOE
#define switch_start_Pin GPIO_PIN_10
#define switch_start_GPIO_Port GPIOE
#define direction_R_Pin GPIO_PIN_9
#define direction_R_GPIO_Port GPIOD
#define direction_N_Pin GPIO_PIN_10
#define direction_N_GPIO_Port GPIOD
#define direction_D_Pin GPIO_PIN_11
#define direction_D_GPIO_Port GPIOD
#define speed_A_Pin GPIO_PIN_12
#define speed_A_GPIO_Port GPIOD
#define speed_A_EXTI_IRQn EXTI15_10_IRQn
#define speed_B_Pin GPIO_PIN_13
#define speed_B_GPIO_Port GPIOD
#define speed_B_EXTI_IRQn EXTI15_10_IRQn
#define rpm_A_Pin GPIO_PIN_14
#define rpm_A_GPIO_Port GPIOD
#define rpm_A_EXTI_IRQn EXTI15_10_IRQn
#define rpm_B_Pin GPIO_PIN_15
#define rpm_B_GPIO_Port GPIOD
#define rpm_B_EXTI_IRQn EXTI15_10_IRQn
#define digital_in_Pin GPIO_PIN_6
#define digital_in_GPIO_Port GPIOC
#define digital_out_Pin GPIO_PIN_7
#define digital_out_GPIO_Port GPIOC
#define pressure_switch_0_Pin GPIO_PIN_8
#define pressure_switch_0_GPIO_Port GPIOC
#define pressure_switch_2_Pin GPIO_PIN_9
#define pressure_switch_2_GPIO_Port GPIOC
#define pressure_switch_1_Pin GPIO_PIN_8
#define pressure_switch_1_GPIO_Port GPIOA
#define RS485_DE_Pin GPIO_PIN_3
#define RS485_DE_GPIO_Port GPIOD
#define RS485_RE_Pin GPIO_PIN_4
#define RS485_RE_GPIO_Port GPIOD
#define mode_Pin GPIO_PIN_7
#define mode_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
