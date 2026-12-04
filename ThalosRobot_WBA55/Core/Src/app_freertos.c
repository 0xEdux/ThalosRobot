/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : FreeRTOS applicative file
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

/* Includes ------------------------------------------------------------------*/
#include "app_freertos.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "LD2450.h"
#include "encoder.h"
#include "motor.h"
#include "main.h"
#include "VL6180X.h"
#include "AMG88X.h"
#include "MAX17048.h" 
#include "ld2450_kalman.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct {
  LD2450_Handle_t       *radar;
  uint8_t                id;
  UART_HandleTypeDef    *huart;
  osMessageQueueId_t     queue;
  osSemaphoreId_t        sem;
} RadarTaskCfg_t;

typedef struct {
  int16_t x, y, speed;
  uint8_t src;             // bit0 = visto por R1, bit1 = visto por R2
} Fused_Target_t;

#define MAX_FUSED    6

typedef struct {
  uint32_t timestamp;
  uint8_t  count;
  Fused_Target_t t[MAX_FUSED];
} Fused_Msg_t;

typedef struct {
  Fused_Msg_t fused;
} RobotState_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define T_HEARTBEAT_MS      250U      // Cambio de estado del LED verde (Task Heartbeat)

#define DISTANCE_T   45   // mm entre radares
#define MAX_AGE_MS   150   // un frame más viejo se descarta
#define GATE_MM      300   // distancia máxima para considerar el mismo blanco
#define TS_MS         40

#define STOP_X_MM         2000   // banda lateral (±) para frenar
#define STOP_Y_MM         60   // distancia de frenado
#define HYST_X_MM          30   // margen extra para reanudar (lateral)
#define HYST_Y_MM         10   // margen extra para reanudar (distancia)
#define STATE_MAX_AGE_MS  300

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

extern I2C_HandleTypeDef hi2c1;

RadarTaskCfg_t cfg1, cfg2;

RobotState_t robot_state;

extern LD2450_Handle_t radar1;
extern LD2450_Handle_t radar2;

extern Motor_Handler_t motorA;
extern Motor_Handler_t motorB;

extern Encoder_Handler_t encoderA;
extern Encoder_Handler_t encoderB;

extern UART_HandleTypeDef hlpuart1;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;

extern VL6180X_Handle_t sensor_distance1;
extern VL6180X_Handle_t sensor_distance2;
extern VL6180X_Handle_t sensor_distance3;

extern AMG88XX_Handle_t sensor_matrix;
int32_t amg_frame[AMG88XX_PIXEL_COUNT];

extern MAX17048_Handle_t sensor_battery;


extern I2CBus_t i2bus;

Fused_Target_t targets[MAX_FUSED];


/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for motionTask */
osThreadId_t motionTaskHandle;
const osThreadAttr_t motionTask_attributes = {
  .name = "motionTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for heartbeatTask */
osThreadId_t heartbeatTaskHandle;
const osThreadAttr_t heartbeatTask_attributes = {
  .name = "heartbeatTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 64 * 4
};
/* Definitions for telemetryTask */
osThreadId_t telemetryTaskHandle;
const osThreadAttr_t telemetryTask_attributes = {
  .name = "telemetryTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 512 * 4
};
/* Definitions for process1Tracking */
osThreadId_t process1TrackingHandle;
const osThreadAttr_t process1Tracking_attributes = {
  .name = "process1Tracking",
  .priority = (osPriority_t) osPriorityNormal1,
  .stack_size = 256 * 4
};
/* Definitions for process2Tracking */
osThreadId_t process2TrackingHandle;
const osThreadAttr_t process2Tracking_attributes = {
  .name = "process2Tracking",
  .priority = (osPriority_t) osPriorityNormal1,
  .stack_size = 256 * 4
};
/* Definitions for fusionLD */
osThreadId_t fusionLDHandle;
const osThreadAttr_t fusionLD_attributes = {
  .name = "fusionLD",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for motorTask */
osThreadId_t motorTaskHandle;
const osThreadAttr_t motorTask_attributes = {
  .name = "motorTask",
  .priority = (osPriority_t) osPriorityNormal2,
  .stack_size = 256 * 4
};
/* Definitions for vl1Task */
osThreadId_t vl1TaskHandle;
const osThreadAttr_t vl1Task_attributes = {
  .name = "vl1Task",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for vl2Task */
osThreadId_t vl2TaskHandle;
const osThreadAttr_t vl2Task_attributes = {
  .name = "vl2Task",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for vl3Task */
osThreadId_t vl3TaskHandle;
const osThreadAttr_t vl3Task_attributes = {
  .name = "vl3Task",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 128 * 4
};
/* Definitions for amgTask */
osThreadId_t amgTaskHandle;
const osThreadAttr_t amgTask_attributes = {
  .name = "amgTask",
  .priority = (osPriority_t) osPriorityNormal1,
  .stack_size = 256 * 4
};
/* Definitions for batteryTask */
osThreadId_t batteryTaskHandle;
const osThreadAttr_t batteryTask_attributes = {
  .name = "batteryTask",
  .priority = (osPriority_t) osPriorityBelowNormal,
  .stack_size = 128 * 4
};
/* Definitions for telemetryMutex */
osMutexId_t telemetryMutexHandle;
const osMutexAttr_t telemetryMutex_attributes = {
  .name = "telemetryMutex"
};
/* Definitions for globalRobotStateMutex */
osMutexId_t globalRobotStateMutexHandle;
const osMutexAttr_t globalRobotStateMutex_attributes = {
  .name = "globalRobotStateMutex"
};
/* Definitions for i2cBusMutex */
osMutexId_t i2cBusMutexHandle;
const osMutexAttr_t i2cBusMutex_attributes = {
  .name = "i2cBusMutex"
};
/* Definitions for trackingQueue */
osMessageQueueId_t trackingQueueHandle;
const osMessageQueueAttr_t trackingQueue_attributes = {
  .name = "trackingQueue"
};
/* Definitions for fusedQueue */
osMessageQueueId_t fusedQueueHandle;
const osMessageQueueAttr_t fusedQueue_attributes = {
  .name = "fusedQueue"
};
/* Definitions for ldRxSem1 */
osSemaphoreId_t ldRxSem1Handle;
const osSemaphoreAttr_t ldRxSem1_attributes = {
  .name = "ldRxSem1"
};
/* Definitions for ldRxSem2 */
osSemaphoreId_t ldRxSem2Handle;
const osSemaphoreAttr_t ldRxSem2_attributes = {
  .name = "ldRxSem2"
};
/* Definitions for humanSem */
osSemaphoreId_t humanSemHandle;
const osSemaphoreAttr_t humanSem_attributes = {
  .name = "humanSem"
};
/* Definitions for i2cBusSem */
osSemaphoreId_t i2cBusSemHandle;
const osSemaphoreAttr_t i2cBusSem_attributes = {
  .name = "i2cBusSem"
};
/* Definitions for vlSem1 */
osSemaphoreId_t vlSem1Handle;
const osSemaphoreAttr_t vlSem1_attributes = {
  .name = "vlSem1"
};
/* Definitions for vlSem2 */
osSemaphoreId_t vlSem2Handle;
const osSemaphoreAttr_t vlSem2_attributes = {
  .name = "vlSem2"
};
/* Definitions for vlSem3 */
osSemaphoreId_t vlSem3Handle;
const osSemaphoreAttr_t vlSem3_attributes = {
  .name = "vlSem3"
};
/* Definitions for amgIntSem */
osSemaphoreId_t amgIntSemHandle;
const osSemaphoreAttr_t amgIntSem_attributes = {
  .name = "amgIntSem"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

uint8_t normalize(const LD2450_Msg_t *m, int16_t x_offset, uint8_t src, Fused_Target_t *out) {
    uint8_t n = 0;

    for(int i = 0; i < 3; i++) {
      const LD2450_Target_t *t = &m->frame.t[i];
      if(!target_valid(t)) continue;

      out[n].x = t->x + x_offset;
      out[n].y = t->y;
      out[n].speed = t->speed;
      out[n].src = src;

      n++;
    }

    return n;
}

void push(LD2450_Msg_t *out, uint8_t *count, const LD2450_Target_t *t) {
  if(*count >= 3) return;
  out->frame.t[*count] = *t;

  (*count)++;
}

void RadarTask_Run(RadarTaskCfg_t *config) {
  // Cast the argument to the radar task configuration structure
  RadarTaskCfg_t *c = (RadarTaskCfg_t *)config;

  // Initialize the radar peripheral; enter error handler if initialization fails
  if (LD2450_Init(c->radar, c->id, c->huart, c->queue, c->sem) != HAL_OK)
  {
      Error_Handler();
  }

  /* Infinite loop */
  for (;;)
  {
      // Process radar data; if it fails, delay execution to free up CPU
      if (LD2450_Process(c->radar) != HAL_OK)
      {
          osDelay(100);
      }
  }
}

void UART_Print(const char *msg){
	osMutexAcquire(telemetryMutexHandle, osWaitForever);
	HAL_UART_Transmit(&huart1, (const uint8_t *)msg, (uint16_t)strlen(msg), 100);
	osMutexRelease(telemetryMutexHandle);
}

/* USER CODE END FunctionPrototypes */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* creation of telemetryMutex */
  telemetryMutexHandle = osMutexNew(&telemetryMutex_attributes);

  /* creation of globalRobotStateMutex */
  globalRobotStateMutexHandle = osMutexNew(&globalRobotStateMutex_attributes);

  /* creation of i2cBusMutex */
  i2cBusMutexHandle = osMutexNew(&i2cBusMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */
  /* creation of ldRxSem1 */
  ldRxSem1Handle = osSemaphoreNew(1, 0, &ldRxSem1_attributes);

  /* creation of ldRxSem2 */
  ldRxSem2Handle = osSemaphoreNew(1, 0, &ldRxSem2_attributes);

  /* creation of humanSem */
  humanSemHandle = osSemaphoreNew(1, 0, &humanSem_attributes);

  /* creation of i2cBusSem */
  i2cBusSemHandle = osSemaphoreNew(1, 0, &i2cBusSem_attributes);

  /* creation of vlSem1 */
  vlSem1Handle = osSemaphoreNew(1, 1, &vlSem1_attributes);

  /* creation of vlSem2 */
  vlSem2Handle = osSemaphoreNew(1, 1, &vlSem2_attributes);

  /* creation of vlSem3 */
  vlSem3Handle = osSemaphoreNew(1, 1, &vlSem3_attributes);

  /* creation of amgIntSem */
  amgIntSemHandle = osSemaphoreNew(1, 0, &amgIntSem_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */
  /* creation of trackingQueue */
  trackingQueueHandle = osMessageQueueNew (6, sizeof(LD2450_Msg_t), &trackingQueue_attributes);
  /* creation of fusedQueue */
  fusedQueueHandle = osMessageQueueNew (8, sizeof(Fused_Msg_t), &fusedQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */

  cfg1 = (RadarTaskCfg_t){ &radar1, 1, &hlpuart1, trackingQueueHandle, ldRxSem1Handle };
  cfg2 = (RadarTaskCfg_t){ &radar2, 2, &huart2, trackingQueueHandle, ldRxSem2Handle };
  /* USER CODE END RTOS_QUEUES */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of motionTask */
  motionTaskHandle = osThreadNew(StartMotionTask, NULL, &motionTask_attributes);

  /* creation of heartbeatTask */
  heartbeatTaskHandle = osThreadNew(StartHeatbeatTask, NULL, &heartbeatTask_attributes);

  /* creation of telemetryTask */
  telemetryTaskHandle = osThreadNew(StartTelemetryTask, NULL, &telemetryTask_attributes);

  /* creation of process1Tracking */
  process1TrackingHandle = osThreadNew(StartProcessTracking1, NULL, &process1Tracking_attributes);

  /* creation of process2Tracking */
  process2TrackingHandle = osThreadNew(StartProcessTracking2, NULL, &process2Tracking_attributes);

  /* creation of fusionLD */
  fusionLDHandle = osThreadNew(StartFusionLD, NULL, &fusionLD_attributes);

  /* creation of motorTask */
  motorTaskHandle = osThreadNew(StartMotorTask, NULL, &motorTask_attributes);

  /* creation of vl1Task */
  vl1TaskHandle = osThreadNew(vl1StartTask, NULL, &vl1Task_attributes);

  /* creation of vl2Task */
  vl2TaskHandle = osThreadNew(vl2StartTask, NULL, &vl2Task_attributes);

  /* creation of vl3Task */
  vl3TaskHandle = osThreadNew(vl3StartTask, NULL, &vl3Task_attributes);

  /* creation of amgTask */
  amgTaskHandle = osThreadNew(StartAmgTask, NULL, &amgTask_attributes);

  /* creation of batteryTask */
  batteryTaskHandle = osThreadNew(StartBatteryTask, NULL, &batteryTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  I2CBus_Init(&i2bus, &hi2c1, i2cBusMutexHandle, i2cBusSemHandle);

  VL6180X_Init(&sensor_distance1, &i2bus, vlSem1Handle, VL_CENTER_Pin, VL_CENTER_CE_GPIO_Port, VL_CENTER_CE_Pin);
  VL6180X_Init(&sensor_distance2, &i2bus, vlSem2Handle, VL_LEFT_Pin, VL_LEFT_CE_GPIO_Port, VL_LEFT_CE_Pin);
  VL6180X_Init(&sensor_distance3, &i2bus, vlSem3Handle, VL_RIGHT_Pin, VL_RIGHT_CE_GPIO_Port, VL_RIGHT_CE_Pin);

  AMG88XX_Init(&sensor_matrix, &i2bus, AMG88XX_ADDR_LOW, 0, 0);
  MAX17048_Init(&sensor_battery, &i2bus);
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}
/* USER CODE BEGIN Header_StartDefaultTask */
/**
* @brief Function implementing the defaultTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN defaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END defaultTask */
}

/* USER CODE BEGIN Header_StartMotionTask */
/**
* @brief Function implementing the motionTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotionTask */
void StartMotionTask(void *argument)
{
  /* USER CODE BEGIN motionTask */
  /* Infinite loop */
  uint8_t blocked = 1;   // start braking if no new data
  int8_t  sent    = -1;  // last option sent

  for(;;)
  {
    RobotState_t snap;
    osMutexAcquire(globalRobotStateMutexHandle, osWaitForever);
    snap = robot_state;
    osMutexRelease(globalRobotStateMutexHandle);

    uint8_t stale = (osKernelGetTickCount() - snap.fused.timestamp) > STATE_MAX_AGE_MS;

    // histeresis
    int16_t lim_x = blocked ? (STOP_X_MM + HYST_X_MM) : STOP_X_MM;
    int16_t lim_y = blocked ? (STOP_Y_MM + HYST_Y_MM) : STOP_Y_MM;

    uint8_t in_zone = 0;
    if (!stale) {
      for (uint8_t i = 0; i < snap.fused.count; i++) {
        int16_t x = snap.fused.t[i].x;
        int16_t y = snap.fused.t[i].y;
        if (abs(x) < lim_x && y > 0 && y < lim_y) { in_zone = 1; break; }
      }
    }

    blocked = stale || in_zone;

    if (blocked != sent) {
      sent = blocked;
      if (blocked) {
        Motor_SetRef(&motorA, 0.0f);
        Motor_SetRef(&motorB, 0.0f);
        Motor_SetDirection(&motorA, MOTOR_BRAKE);
        Motor_SetDirection(&motorB, MOTOR_BRAKE);
      } else {
        Motor_SetDirection(&motorA, MOTOR_FORWARD);
        Motor_SetDirection(&motorB, MOTOR_FORWARD);
        Motor_SetRef(&motorA, 100.0f);
        Motor_SetRef(&motorB, 100.0f);
      }
    }

    osDelay(10);
  }
  /* USER CODE END motionTask */
}

/* USER CODE BEGIN Header_StartHeatbeatTask */
/**
* @brief Function implementing the heartbeatTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartHeatbeatTask */
void StartHeatbeatTask(void *argument)
{
  /* USER CODE BEGIN heartbeatTask */
  /* Infinite loop */
  for(;;)
  {
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    UART_Print("Heartbeat!!\r\n");
	  osDelay(T_HEARTBEAT_MS);
  }
  /* USER CODE END heartbeatTask */
}

/* USER CODE BEGIN Header_StartTelemetryTask */
/**
* @brief Function implementing the telemetryTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTelemetryTask */
void StartTelemetryTask(void *argument)
{
  /* USER CODE BEGIN telemetryTask */
  /* Infinite loop */
  Fused_Msg_t m;
  char line[160];
  for(;;)
  {
    // print LD2450
    osStatus_t status = osMessageQueueGet(fusedQueueHandle, &m, NULL, 200);
    if (status == osOK) {
      size_t n = 0;

      for (int i = 0; i < m.count; i++) {
        const Fused_Target_t *t = &m.t[i];

        n += snprintf(line + n, sizeof(line) - n,
                      "T%d x=%d y=%d v=%d src=%u | ",
                      i + 1, t->x, t->y, t->speed, (unsigned)t->src);
        if (n >= sizeof(line) - 3) break;
      }

      if (n == 0) {
        snprintf(line, sizeof(line), "sin blancos\r\n");
      } else {
        n -= 3;
        snprintf(line + n, sizeof(line) - n, "\r\n");
      }
      UART_Print(line);
    } else if (status == osErrorTimeout) {
      UART_Print("radar sin datos\r\n");
    }

    char line2[160];
    snprintf(line2, sizeof(line2),
             "A: rpm=%.1f u=%.0f I=%.1f | B: rpm=%.1f u=%.0f I=%.1f\r\n",
             motorA.rpm, motorA.u, motorA.integral,
             motorB.rpm, motorB.u, motorB.integral);

    UART_Print(line2);
  }
  /* USER CODE END telemetryTask */
}

/* USER CODE BEGIN Header_StartProcessTracking1 */
/**
* @brief Function implementing the process1Tracking thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartProcessTracking1 */
void StartProcessTracking1(void *argument)
{
  /* USER CODE BEGIN process1Tracking */
  /* Infinite loop */
  RadarTask_Run(&cfg1);
  /* USER CODE END process1Tracking */
}

/* USER CODE BEGIN Header_StartProcessTracking2 */
/**
* @brief Function implementing the process2Tracking thread.
* @param argument: Not used 
* @retval None
*/
/* USER CODE END Header_StartProcessTracking2 */
void StartProcessTracking2(void *argument)
{
  /* USER CODE BEGIN process2Tracking */
  /* Infinite loop */
  RadarTask_Run(&cfg2);
  /* USER CODE END process2Tracking */
}

/* USER CODE BEGIN Header_StartFusionLD */
/**
* @brief Function implementing the fusionLD thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartFusionLD */
void StartFusionLD(void *argument)
{
  /* USER CODE BEGIN fusionLD */
  /* Infinite loop */
  LD2450_Msg_t m;
  LD2450_Msg_t latest[2];
  uint8_t have[2] = {0, 0};

  // Inicializar parámetros y pool de filtros Kalman (1 por cada objetivo posible)
  LD2450_KF_Params_t kf_params;
  LD2450_Kalman_t    kf_tracks[MAX_FUSED];
  LD2450_KF_DefaultParams(&kf_params);
  for (int k = 0; k < MAX_FUSED; k++) {
    LD2450_KF_Reset(&kf_tracks[k]);
  }

  for (;;)
  {
    osStatus_t status = osMessageQueueGet(trackingQueueHandle, &m, NULL, 200);
    if (status != osOK) continue;
    if (m.id < 1 || m.id > 2) continue;

    latest[m.id - 1] = m;
    have[m.id - 1] = 1;

    uint32_t now = osKernelGetTickCount();
    uint8_t fresh[2];
    for (int r = 0; r < 2; r++) {
      fresh[r] = have[r] && ((now - latest[r].timestamp) < MAX_AGE_MS);
    }

    Fused_Target_t a[3], b[3];
    uint8_t na = fresh[0] ? normalize(&latest[0], -(DISTANCE_T / 2), 0x01, a) : 0;
    uint8_t nb = fresh[1] ? normalize(&latest[1],  (DISTANCE_T / 2), 0x02, b) : 0;
    uint8_t used_b[3] = {0, 0, 0};

    Fused_Msg_t raw_out = { .timestamp = now, .count = 0 };

    // --- ETAPA 1: Fusión espacial R1 + R2 ---
    for (int i = 0; i < na; i++) {
      int best = -1;
      int32_t best_d2 = (int32_t)GATE_MM * GATE_MM;

      for (int j = 0; j < nb; j++) {
        if (used_b[j]) continue;
        int32_t dx = a[i].x - b[j].x;
        int32_t dy = a[i].y - b[j].y;
        int32_t d2 = dx * dx + dy * dy;
        if (d2 < best_d2) { best_d2 = d2; best = j; }
      }

      Fused_Target_t *o = &raw_out.t[raw_out.count++];
      if (best >= 0) {
        used_b[best] = 1;
        o->x     = (a[i].x + b[best].x) / 2;
        o->y     = (a[i].y + b[best].y) / 2;
        o->speed = (a[i].speed + b[best].speed) / 2;
        o->src   = 0x03;
      } else {
        *o = a[i];
      }
    }

    for (int j = 0; j < nb; j++) {
      if (!used_b[j]) raw_out.t[raw_out.count++] = b[j];
    }

    // --- ETAPA 2: Expirar filtros de objetivos que desaparecieron ---
    for (int k = 0; k < MAX_FUSED; k++) {
      if (kf_tracks[k].initialized && (now - kf_tracks[k].last_tick) > MAX_AGE_MS) {
        LD2450_KF_Reset(&kf_tracks[k]);
      }
    }

    // --- ETAPA 3: Asociación temporal y actualización Kalman ---
    uint8_t track_used[MAX_FUSED] = {0};
    Fused_Msg_t out = { .timestamp = now, .count = 0 };

    for (uint8_t i = 0; i < raw_out.count; i++) {
      int best_k = -1;
      // Radio de asociación temporal (2x GATE_MM para tolerar movimiento rápido)
      float best_dist2 = (float)(GATE_MM * 2) * (float)(GATE_MM * 2);

      // Buscar el filtro activo más cercano a esta medición
      for (int k = 0; k < MAX_FUSED; k++) {
        if (!kf_tracks[k].initialized || track_used[k]) continue;
        float dx = (float)raw_out.t[i].x - kf_tracks[k].s[0];
        float dy = (float)raw_out.t[i].y - kf_tracks[k].s[1];
        float d2 = dx * dx + dy * dy;
        if (d2 < best_dist2) {
          best_dist2 = d2;
          best_k = k;
        }
      }

      // Si es un blanco nuevo, tomar un filtro libre
      if (best_k < 0) {
        for (int k = 0; k < MAX_FUSED; k++) {
          if (!kf_tracks[k].initialized) {
            best_k = k;
            break;
          }
        }
      }

      if (best_k >= 0) {
        track_used[best_k] = 1;
        uint8_t flag = LD2450_KF_Update(&kf_tracks[best_k], &kf_params, now,
                                        (float)raw_out.t[i].x, (float)raw_out.t[i].y);

        // Guardar estado filtrado (incluso si flag == 1, mantiene la predicción suave)
        Fused_Target_t *ft = &out.t[out.count++];
        ft->x     = (int16_t)lroundf(kf_tracks[best_k].s[0]);
        ft->y     = (int16_t)lroundf(kf_tracks[best_k].s[1]);
        ft->speed = (int16_t)lroundf(hypotf(kf_tracks[best_k].s[2], kf_tracks[best_k].s[3]));
        ft->src   = raw_out.t[i].src;
        (void)flag; // Opcional: puedes guardar 'flag' en Fused_Target_t si quieres depurarlo
      }
    }

    // Publicar datos ya filtrados hacia TelemetryTask y MotionTask
    osMessageQueuePut(fusedQueueHandle, &out, 0, 0);
    osMutexAcquire(globalRobotStateMutexHandle, osWaitForever);
    robot_state.fused = out;
    osMutexRelease(globalRobotStateMutexHandle);
  }
  /* USER CODE END fusionLD */
}

/* USER CODE BEGIN Header_StartMotorTask */
/**
* @brief Function implementing the motorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void *argument)
{
  /* USER CODE BEGIN motorTask */
  /* Infinite loop */
  const uint32_t period = (TS_MS * osKernelGetTickFreq()) / 1000U;
  uint32_t tick = osKernelGetTickCount();

  for(;;)
  {
    tick += period;
    osDelayUntil(tick);

    uint32_t now = HAL_GetTick();
    Motor_Step(&motorA, TS_MS / 1000.0f, now);
    Motor_Step(&motorB, TS_MS / 1000.0f, now);
  }
  /* USER CODE END motorTask */
}

/* USER CODE BEGIN Header_vl1StartTask */
/**
* @brief Function implementing the vl1Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_vl1StartTask */
void vl1StartTask(void *argument)
{
  /* USER CODE BEGIN vl1Task */
  VL6180X_Start(&sensor_distance1, 0x29, 50);
  VL6180X_Range_t r;
  /* Infinite loop */
  for(;;)
  {
    if(VL6180X_ReadDistance(&sensor_distance1, &r) == HAL_OK &&
      r.range_status == VL6180X_DATA_OK) {
      // use r.distance_mm
    }
    osDelay(20);
  }
  /* USER CODE END vl1Task */
}

/* USER CODE BEGIN Header_vl2StartTask */
/**
* @brief Function implementing the vl2Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_vl2StartTask */
void vl2StartTask(void *argument)
{
  /* USER CODE BEGIN vl2Task */
  VL6180X_Start(&sensor_distance2, 0x30, 50);
  VL6180X_Range_t r;
  /* Infinite loop */
  for(;;)
  {
    if(VL6180X_ReadDistance(&sensor_distance2, &r) == HAL_OK &&
      r.range_status == VL6180X_DATA_OK) {
      // use r.distance_mm
    }
    osDelay(20);
  }
  /* USER CODE END vl2Task */
}

/* USER CODE BEGIN Header_vl3StartTask */
/**
* @brief Function implementing the vl3Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_vl3StartTask */
void vl3StartTask(void *argument)
{
  /* USER CODE BEGIN vl3Task */
  VL6180X_Start(&sensor_distance3, 0x31, 50);
  VL6180X_Range_t r;
  /* Infinite loop */
  for(;;)
  {
    if(VL6180X_ReadDistance(&sensor_distance3, &r) == HAL_OK &&
      r.range_status == VL6180X_DATA_OK) {
      // use r.distance_mm
    }
    osDelay(20);
  }
  /* USER CODE END vl3Task */
}

/* USER CODE BEGIN Header_StartAmgTask */
/**
* @brief Function implementing the amgTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartAmgTask */
void StartAmgTask(void *argument)
{
  /* USER CODE BEGIN amgTask */
  /* Infinite loop */

  AMG88XX_Start(&sensor_matrix, AMG88XX_FPSC_10FPS);
  for(;;)
  {
    AMG88XX_ReadPixels(&sensor_matrix, amg_frame);
    osDelay(100);
  }
  /* USER CODE END amgTask */
}

/* USER CODE BEGIN Header_StartBatteryTask */
/**
* @brief Function implementing the batteryTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartBatteryTask */
void StartBatteryTask(void *argument)
{
  /* USER CODE BEGIN batteryTask */
  MAX17048_Start(&sensor_battery);
  
  /* Infinite loop */
  for(;;)
  {
    float battery = 0;
    MAX17048_ReadPercent(&sensor_battery, &battery);
    osDelay(300);
  }
  /* USER CODE END batteryTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

