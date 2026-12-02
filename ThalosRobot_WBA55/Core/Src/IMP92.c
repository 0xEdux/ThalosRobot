#include "IMP92.h"
#include <stddef.h>

// Registros internos del MPU. 
#define MPU_REG_PWR_MGMT_1    0x6BU
#define MPU_REG_PWR_MGMT_2    0x6CU
#define MPU_REG_GYRO_CONFIG   0x1BU
#define MPU_REG_GYRO_XOUT_H   0x43U

#define MPU_TIMEOUT_MS       100U
#define MPU_GYRO_SENSITIVITY  65.5f

I2CStatus_t MPU_Init(MPU_Handle_t *imu, I2CBus_t *bus, uint8_t address7) {
    I2CStatus_t status;
    uint8_t value;

    if (imu == NULL) {
        return I2C_ERR_BUS;
    }

    imu->initialized = 0U;

    if (bus == NULL ||
        (address7 != 0x68U && address7 != 0x69U)) {
        return I2C_ERR_BUS;
    }

    imu->bus = bus;
    imu->address7 = address7;

    // Despertar el sensor. 
    value = 0x01U;

    status = I2CBus_MemWrite(
        bus, address7,
        MPU_REG_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT,
        &value, 1U, MPU_TIMEOUT_MS
    );

    if (status != I2C_OK) {
        return status;
    }

    // Habilitar los ejes del acelerómetro y giroscopio. 
    value = 0x00U;

    status = I2CBus_MemWrite(
        bus, address7,
        MPU_REG_PWR_MGMT_2, I2C_MEMADD_SIZE_8BIT,
        &value, 1U, MPU_TIMEOUT_MS
    );

    if (status != I2C_OK) {
        return status;
    }

    // Configurar el giroscopio en +/-500 grados/segundo. 
    value = 0x08U;

    status = I2CBus_MemWrite(
        bus, address7,
        MPU_REG_GYRO_CONFIG, I2C_MEMADD_SIZE_8BIT,
        &value, 1U, MPU_TIMEOUT_MS
    );

    if (status != I2C_OK) {
        return status;
    }

    // Esperar 100 ms para que se estabilice el giroscopio. 
    osDelay((100U * osKernelGetTickFreq() + 999U) / 1000U);

    imu->initialized = 1U;

    return I2C_OK;
}

I2CStatus_t MPU_ReadGyro(MPU_Handle_t *imu, MPU_Gyro_t *gyro) {
    uint8_t data[6];
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;
    I2CStatus_t status;

    if (imu == NULL || gyro == NULL ||
        imu->initialized == 0U) {
        return I2C_ERR_BUS;
    }

    // Leer los seis bytes de X, Y y Z en una transferencia. 
    status = I2CBus_MemRead(
        imu->bus, imu->address7,
        MPU_REG_GYRO_XOUT_H, I2C_MEMADD_SIZE_8BIT,
        data, sizeof(data), MPU_TIMEOUT_MS
    );

    if (status != I2C_OK) {
        return status;
    }

    // Cada eje ocupa dos bytes: primero alto, después bajo. 
    raw_x = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    raw_y = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    raw_z = (int16_t)(((uint16_t)data[4] << 8) | data[5]);

    // Convertir la lectura a grados por segundo. 
    gyro->x_dps = (float)raw_x / MPU_GYRO_SENSITIVITY;
    gyro->y_dps = (float)raw_y / MPU_GYRO_SENSITIVITY;
    gyro->z_dps = (float)raw_z / MPU_GYRO_SENSITIVITY;

    return I2C_OK;
}