/*
 * i2c_bus.c
 *
 *  Created on: 26 nov 2026
 *      Author: juanb
 */

#include "i2c_bus.h"

enum { I2C_IDLE, I2C_TRANSFER, I2C_ABORTING };

static uint32_t ms_to_ticks(uint32_t ms) {
    return (uint32_t)(((uint64_t)ms * osKernelGetTickFreq() + 999U) / 1000U);
}

I2CStatus_t I2CBus_Init(I2CBus_t *bus, I2C_HandleTypeDef *hi2c,
                       osMutexId_t mutex, osSemaphoreId_t done_sem) {
    if(bus == NULL || hi2c == NULL || mutex == NULL || done_sem == NULL) return I2C_ERR_BUS;
    bus->hi2c = hi2c;
    bus->mutex = mutex;
    bus->done_sem = done_sem;
    bus->error = HAL_I2C_ERROR_NONE;
    bus->state = I2C_IDLE;
    return I2C_OK;
}

// libera sda con pulsos de scl si un sensor dejo el bus ocupado
static uint8_t i2c_clear_lines(void) {
    GPIO_InitTypeDef gpio = {0};
    const uint32_t pause = ms_to_ticks(1U);
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_3;
    HAL_GPIO_Init(GPIOB, &gpio);
    osDelay(pause);
    if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) return 0;
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET) return 1;

    for(uint32_t i = 0; i < 9U; ++i) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
        osDelay(pause);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
        osDelay(pause);
        if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) return 0;
        if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET) break;
    }

    // genera una condicion de parada para que los sensores liberen el bus
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
    osDelay(pause);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
    osDelay(pause);
    if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) return 0;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
    osDelay(pause);
    return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET;
}

// mantiene el mutex hasta cancelar la transferencia y recuperar el bus
static I2CStatus_t i2c_recover(I2CBus_t *bus, uint16_t addr7) {
    bus->state = I2C_ABORTING;
    while(osSemaphoreAcquire(bus->done_sem, 0) == osOK) { }
    if(HAL_I2C_Master_Abort_IT(bus->hi2c, addr7 << 1) == HAL_OK) {
        osSemaphoreAcquire(bus->done_sem, ms_to_ticks(I2C_ABORT_TIMEOUT_MS));
    }
    bus->state = I2C_IDLE;

    if(HAL_I2C_DeInit(bus->hi2c) != HAL_OK) return I2C_ERR_BUS;
    uint8_t lines_ok = 1;
    if(bus->hi2c->Instance == I2C1) {
        __HAL_RCC_I2C1_FORCE_RESET();
        __HAL_RCC_I2C1_RELEASE_RESET();
        HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
        HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
        lines_ok = i2c_clear_lines();
    }
    HAL_StatusTypeDef status = HAL_I2C_Init(bus->hi2c);
    while(osSemaphoreAcquire(bus->done_sem, 0) == osOK) { }
    return status == HAL_OK && lines_ok ? I2C_OK : I2C_ERR_BUS;
}

// espera la confirmacion de los callbacks y recupera el bus si vence el tiempo
static I2CStatus_t wait_done(I2CBus_t *bus, uint16_t addr7, uint32_t ticks) {
    if(osSemaphoreAcquire(bus->done_sem, ticks) != osOK) {
        i2c_recover(bus, addr7);
        return I2C_ERR_TIMEOUT;
    }
    uint32_t error = bus->error;
    if(error == HAL_I2C_ERROR_NONE) return I2C_OK;
    if(error != HAL_I2C_ERROR_AF || HAL_I2C_GetState(bus->hi2c) != HAL_I2C_STATE_READY ||
       __HAL_I2C_GET_FLAG(bus->hi2c, I2C_FLAG_BUSY)) {
        i2c_recover(bus, addr7);
    }
    return error == HAL_I2C_ERROR_AF ? I2C_ERR_NACK : I2C_ERR_BUS;
}

static I2CStatus_t i2c_transfer(I2CBus_t *bus, uint16_t addr7, uint16_t reg,
                               uint16_t reg_size, uint8_t *buf, uint16_t len,
                               uint32_t timeout_ms, uint8_t write) {
    if(bus == NULL || bus->hi2c == NULL || bus->mutex == NULL || bus->done_sem == NULL ||
       buf == NULL || len == 0U || addr7 > 0x7FU || timeout_ms == 0U ||
       timeout_ms == osWaitForever) return I2C_ERR_BUS;
    uint32_t ticks = ms_to_ticks(timeout_ms);
    // permite una sola transferencia en el bus compartido
    if(osMutexAcquire(bus->mutex, ticks) != osOK) return I2C_ERR_BUSY;

    I2CStatus_t status = I2C_OK;
    if(HAL_I2C_GetState(bus->hi2c) != HAL_I2C_STATE_READY ||
       __HAL_I2C_GET_FLAG(bus->hi2c, I2C_FLAG_BUSY)) {
        status = i2c_recover(bus, addr7);
        if(status != I2C_OK) goto done;
    }

    while(osSemaphoreAcquire(bus->done_sem, 0) == osOK) { }
    bus->error = HAL_I2C_ERROR_NONE;
    bus->state = I2C_TRANSFER;
    HAL_StatusTypeDef started = write
        ? HAL_I2C_Mem_Write_IT(bus->hi2c, addr7 << 1, reg, reg_size, buf, len)
        : HAL_I2C_Mem_Read_IT(bus->hi2c, addr7 << 1, reg, reg_size, buf, len);
    if(started == HAL_OK) {
        status = wait_done(bus, addr7, ticks);
    } else {
        status = started == HAL_BUSY ? I2C_ERR_BUSY : I2C_ERR_BUS;
        i2c_recover(bus, addr7);
    }

done:
    bus->state = I2C_IDLE;
    osMutexRelease(bus->mutex);
    return status;
}

uint8_t I2CBus_DeviceReady(I2CBus_t *bus, uint16_t addr7, uint32_t timeout_ms) {
    if(bus == NULL || bus->hi2c == NULL || bus->mutex == NULL || bus->done_sem == NULL ||
       addr7 > 0x7FU || timeout_ms == 0U || timeout_ms == osWaitForever) return 0;
    if(osMutexAcquire(bus->mutex, ms_to_ticks(timeout_ms)) != osOK) return 0;

    uint8_t ready = 0;
    if(HAL_I2C_GetState(bus->hi2c) != HAL_I2C_STATE_READY ||
       __HAL_I2C_GET_FLAG(bus->hi2c, I2C_FLAG_BUSY)) {
        if(i2c_recover(bus, addr7) != I2C_OK) goto done;
    }
    // comprueba si la direccion responde sin modificar registros
    ready = HAL_I2C_IsDeviceReady(bus->hi2c, addr7 << 1, 1U, timeout_ms) == HAL_OK;
    if(HAL_I2C_GetState(bus->hi2c) != HAL_I2C_STATE_READY ||
       __HAL_I2C_GET_FLAG(bus->hi2c, I2C_FLAG_BUSY)) {
        i2c_recover(bus, addr7);
        ready = 0;
    }

done:
    osMutexRelease(bus->mutex);
    return ready;
}

I2CStatus_t I2CBus_MemRead(I2CBus_t *bus, uint16_t addr7, uint16_t reg,
                         uint16_t reg_size, uint8_t *buf, uint16_t len, uint32_t timeout_ms) {
    return i2c_transfer(bus, addr7, reg, reg_size, buf, len, timeout_ms, 0);
}

I2CStatus_t I2CBus_MemWrite(I2CBus_t *bus, uint16_t addr7, uint16_t reg,
                          uint16_t reg_size, const uint8_t *buf, uint16_t len, uint32_t timeout_ms) {
    return i2c_transfer(bus, addr7, reg, reg_size, (uint8_t *)buf, len, timeout_ms, 1);
}

void I2CBus_OnRxCpltCb(I2CBus_t *bus, I2C_HandleTypeDef *h) {
    if(bus == NULL || h == NULL || bus->hi2c != h || bus->state != I2C_TRANSFER) return;
    bus->state = I2C_IDLE;
    osSemaphoreRelease(bus->done_sem);
}

void I2CBus_OnTxCpltCb(I2CBus_t *bus, I2C_HandleTypeDef *h) {
    I2CBus_OnRxCpltCb(bus, h);
}

void I2CBus_OnErrorCb(I2CBus_t *bus, I2C_HandleTypeDef *h) {
    if(bus == NULL || h == NULL || bus->hi2c != h || bus->state != I2C_TRANSFER) return;
    bus->error = HAL_I2C_GetError(h);
    bus->state = I2C_IDLE;
    osSemaphoreRelease(bus->done_sem);
}

void I2CBus_OnAbortCpltCb(I2CBus_t *bus, I2C_HandleTypeDef *h) {
    if(bus == NULL || h == NULL || bus->hi2c != h || bus->state != I2C_ABORTING) return;
    bus->state = I2C_IDLE;
    osSemaphoreRelease(bus->done_sem);
}
