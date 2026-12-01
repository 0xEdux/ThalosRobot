/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.h
  * Description        : FreeRTOS applicative header file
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
#ifndef __APP_FREERTOS_H
#define __APP_FREERTOS_H

#ifdef __cplusplus
extern "C" {
#endif
/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Exported macro -------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */
extern osThreadId_t defaultTaskHandle;
extern osThreadId_t motionTaskHandle;
extern osThreadId_t heartbeatTaskHandle;
extern osThreadId_t telemetryTaskHandle;
extern osThreadId_t process1TrackingHandle;
extern osThreadId_t process2TrackingHandle;
extern osThreadId_t fusionLDHandle;
extern osThreadId_t motorTaskHandle;
extern osThreadId_t vl1TaskHandle;
extern osThreadId_t vl2TaskHandle;
extern osThreadId_t vl3TaskHandle;
extern osThreadId_t amgTaskHandle;
extern osThreadId_t batteryTaskHandle;
extern osMutexId_t telemetryMutexHandle;
extern osMutexId_t globalRobotStateMutexHandle;
extern osMutexId_t i2cBusMutexHandle;
extern osMessageQueueId_t trackingQueueHandle;
extern osMessageQueueId_t fusedQueueHandle;
extern osSemaphoreId_t ldRxSem1Handle;
extern osSemaphoreId_t ldRxSem2Handle;
extern osSemaphoreId_t humanSemHandle;
extern osSemaphoreId_t i2cBusSemHandle;
extern osSemaphoreId_t vlSem1Handle;
extern osSemaphoreId_t vlSem2Handle;
extern osSemaphoreId_t vlSem3Handle;
extern osSemaphoreId_t amgIntSemHandle;

/* Exported function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartMotionTask(void *argument);
void StartHeatbeatTask(void *argument);
void StartTelemetryTask(void *argument);
void StartProcessTracking1(void *argument);
void StartProcessTracking2(void *argument);
void StartFusionLD(void *argument);
void StartMotorTask(void *argument);
void vl1StartTask(void *argument);
void vl2StartTask(void *argument);
void vl3StartTask(void *argument);
void StartAmgTask(void *argument);
void StartBatteryTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

#ifdef __cplusplus
}
#endif
#endif /* __APP_FREERTOS_H */
