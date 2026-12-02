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
#define MOTORA_IN1_Pin GPIO_PIN_6
#define MOTORA_IN1_GPIO_Port GPIOE
#define LD1_Pin GPIO_PIN_0
#define LD1_GPIO_Port GPIOB
#define TCRT_CH1_Pin GPIO_PIN_7
#define TCRT_CH1_GPIO_Port GPIOE
#define TCRT_CH2_Pin GPIO_PIN_8
#define TCRT_CH2_GPIO_Port GPIOE
#define TCRT_CH3_Pin GPIO_PIN_9
#define TCRT_CH3_GPIO_Port GPIOE
#define MOTORB_IN1_Pin GPIO_PIN_10
#define MOTORB_IN1_GPIO_Port GPIOE
#define MOTORB_IN2_Pin GPIO_PIN_12
#define MOTORB_IN2_GPIO_Port GPIOE
#define MOTORA_IN2_Pin GPIO_PIN_15
#define MOTORA_IN2_GPIO_Port GPIOE
#define MOTORA_EN_Pin GPIO_PIN_10
#define MOTORA_EN_GPIO_Port GPIOB
#define LD2_Pin GPIO_PIN_14
#define LD2_GPIO_Port GPIOB
#define USB_OTG_FS_PWR_EN_Pin GPIO_PIN_10
#define USB_OTG_FS_PWR_EN_GPIO_Port GPIOD
#define VL_RIGHT_Pin GPIO_PIN_11
#define VL_RIGHT_GPIO_Port GPIOD
#define VL_RIGHT_EXTI_IRQn EXTI15_10_IRQn
#define VL_LEFT_Pin GPIO_PIN_12
#define VL_LEFT_GPIO_Port GPIOD
#define VL_LEFT_EXTI_IRQn EXTI15_10_IRQn
#define VL_CENTER_Pin GPIO_PIN_13
#define VL_CENTER_GPIO_Port GPIOD
#define VL_CENTER_EXTI_IRQn EXTI15_10_IRQn
#define VL_RIGHT_CE_Pin GPIO_PIN_14
#define VL_RIGHT_CE_GPIO_Port GPIOD
#define VL_LEFT_CE_Pin GPIO_PIN_15
#define VL_LEFT_CE_GPIO_Port GPIOD
#define VL_CENTER_CE_Pin GPIO_PIN_6
#define VL_CENTER_CE_GPIO_Port GPIOG
#define MOTORB_EN_Pin GPIO_PIN_3
#define MOTORB_EN_GPIO_Port GPIOB
#define ENCOB_Pin GPIO_PIN_4
#define ENCOB_GPIO_Port GPIOB
#define ENCOB_EXTI_IRQn EXTI4_IRQn
#define ENCOA_Pin GPIO_PIN_0
#define ENCOA_GPIO_Port GPIOE
#define ENCOA_EXTI_IRQn EXTI0_IRQn
#define LD3_Pin GPIO_PIN_1
#define LD3_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
