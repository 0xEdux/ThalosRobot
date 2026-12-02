#ifndef MPU92_H
#define MPU92_H

#include <stdint.h>
#include "i2c_bus.h"

// Direccion de 7 bits 
#define MPU_I2C_ADDRESS 0x69U

typedef struct {
    I2CBus_t *bus;
    uint8_t address7;
    uint8_t initialized;
} MPU_Handle_t;

// velocidad angular en grados por segundo
typedef struct {
    float x_dps;
    float y_dps;
    float z_dps;
} MPU_Gyro_t;

I2CStatus_t MPU_Init(MPU_Handle_t *imu, I2CBus_t *bus, uint8_t address7);

I2CStatus_t MPU_ReadGyro(MPU_Handle_t *imu, MPU_Gyro_t *gyro);

#endif

//Usamos 0x69 para dejar libre 0x68, que utiliza la matriz. 
// Eso requiere configurar físicamente AD0 en alto. 
// El acceso al bus seguirá pasando por I2CBus, que ya contiene el mutex compartido.