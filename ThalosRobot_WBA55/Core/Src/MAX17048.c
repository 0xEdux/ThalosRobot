#include "MAX17048.h"

/* Helpers */

static HAL_StatusTypeDef i2c_to_hal(I2CStatus_t status) {
    switch(status) {
        case I2C_OK:          return HAL_OK;
        case I2C_ERR_TIMEOUT: return HAL_TIMEOUT;
        case I2C_ERR_BUSY:    return HAL_BUSY;
        default:              return HAL_ERROR;
    }
}

/* Lectura de 16 bits big-endian en una sola transaccion */
static HAL_StatusTypeDef MAX17048_Read16(MAX17048_Handle_t *dev, uint8_t reg, uint16_t *value) {
    uint8_t buf[2] = {0};
    HAL_StatusTypeDef status = i2c_to_hal(I2CBus_MemRead(dev->bus, dev->address, reg,
                                                         I2C_MEMADD_SIZE_8BIT, buf, 2,
                                                         MAX17048_I2C_TIMEOUT_MS));
    if(status != HAL_OK) return status;

    *value = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    return HAL_OK;
}

/* API */

HAL_StatusTypeDef MAX17048_Init(MAX17048_Handle_t *dev, I2CBus_t *bus) {
    if(dev == NULL || bus == NULL) return HAL_ERROR;

    dev->bus = bus;
    dev->address = MAX17048_DEFAULT_ADDR;
    dev->isStarted = 0;

    return HAL_OK;
}

HAL_StatusTypeDef MAX17048_Start(MAX17048_Handle_t *dev) {
    if(dev == NULL) return HAL_ERROR;

    // Verify version
    uint16_t version = 0;
    HAL_StatusTypeDef status = MAX17048_Read16(dev, MAX17048_REG_VERSION, &version);
    if(status != HAL_OK) return status;
    if((version & MAX17048_VERSION_MASK) != MAX17048_VERSION_EXPECTED) return HAL_ERROR;

    dev->isStarted = 1;

    return HAL_OK;
}

HAL_StatusTypeDef MAX17048_ReadVoltage(MAX17048_Handle_t *dev, float *volts) {
    if(dev == NULL || volts == NULL || !dev->isStarted) return HAL_ERROR;

    uint16_t raw = 0;
    HAL_StatusTypeDef status = MAX17048_Read16(dev, MAX17048_REG_VCELL, &raw);
    if(status != HAL_OK) return status;

    *volts = (float)raw * MAX17048_VCELL_LSB_V;
    return HAL_OK;
}

HAL_StatusTypeDef MAX17048_ReadPercent(MAX17048_Handle_t *dev, float *percent) {
    if(dev == NULL || percent == NULL || !dev->isStarted) return HAL_ERROR;

    uint16_t raw = 0;
    HAL_StatusTypeDef status = MAX17048_Read16(dev, MAX17048_REG_SOC, &raw);
    if(status != HAL_OK) return status;

    *percent = (float)raw * MAX17048_SOC_LSB_PCT;
    return HAL_OK;
}

HAL_StatusTypeDef MAX17048_ReadChargeRate(MAX17048_Handle_t *dev, float *pct_per_hour) {
    if(dev == NULL || pct_per_hour == NULL || !dev->isStarted) return HAL_ERROR;

    uint16_t raw = 0;
    HAL_StatusTypeDef status = MAX17048_Read16(dev, MAX17048_REG_CRATE, &raw);
    if(status != HAL_OK) return status;

    *pct_per_hour = (float)(int16_t)raw * MAX17048_CRATE_LSB_PCT_H;
    return HAL_OK;
}

HAL_StatusTypeDef MAX17048_ReadAll(MAX17048_Handle_t *dev, MAX17048_Data_t *data) {
    if(dev == NULL || data == NULL || !dev->isStarted) return HAL_ERROR;

    HAL_StatusTypeDef status = MAX17048_ReadVoltage(dev, &data->voltage_v);
    if(status != HAL_OK) return status;

    status = MAX17048_ReadPercent(dev, &data->soc_pct);
    if(status != HAL_OK) return status;

    return MAX17048_ReadChargeRate(dev, &data->crate_pct_h);
}