#ifndef MAX17048_H
#define MAX17048_H

#include "main.h"
#include "i2c_bus.h"
#include <stdint.h>

// I2C
#define MAX17048_DEFAULT_ADDR           0x36U
#define MAX17048_I2C_TIMEOUT_MS         50U

// 16 bit registers
#define MAX17048_REG_VCELL              0x02U
#define MAX17048_REG_SOC                0x04U
#define MAX17048_REG_VERSION            0x08U
#define MAX17048_REG_CRATE              0x16U

// identifier
#define MAX17048_VERSION_MASK           0xFFF0U
#define MAX17048_VERSION_EXPECTED       0x0010U

// Scales
#define MAX17048_VCELL_LSB_V            78.125e-6f
#define MAX17048_SOC_LSB_PCT            (1.0f / 256.0f)
#define MAX17048_CRATE_LSB_PCT_H        0.208f

typedef struct {
    I2CBus_t *bus;
    uint8_t   address;
    uint8_t   isStarted;
} MAX17048_Handle_t;

typedef struct {
    float voltage_v;
    float soc_pct;
    float crate_pct_h; // + charge / - charge
} MAX17048_Data_t;

HAL_StatusTypeDef MAX17048_Init(MAX17048_Handle_t *dev, I2CBus_t *bus);
HAL_StatusTypeDef MAX17048_Start(MAX17048_Handle_t *dev);

HAL_StatusTypeDef MAX17048_ReadVoltage(MAX17048_Handle_t *dev, float *volts);
HAL_StatusTypeDef MAX17048_ReadPercent(MAX17048_Handle_t *dev, float *percent);
HAL_StatusTypeDef MAX17048_ReadChargeRate(MAX17048_Handle_t *dev, float *pct_per_hour);
HAL_StatusTypeDef MAX17048_ReadAll(MAX17048_Handle_t *dev, MAX17048_Data_t *data);

#endif /* MAX17048_H */