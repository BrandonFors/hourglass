#ifndef ICM20948_H
#define ICM20948_H

#include <stdint.h>


typedef struct{
    uint8_t cur_bank;
    void (*spi_cs_set)(uint8_t);
    void (*spi_transmit)(uint8_t*, uint16_t);
    void (*spi_receive)(uint8_t*, uint16_t);
    float accel_x;
    float accel_y;
    float accel_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float mag_x;
    float mag_y;
    float mag_z;
} icm20948_t;

uint32_t icm20948_register(icm20948_t *icm20948, void *spi_cs_set, void *spi_transmit, void *spi_receive);
void icm20948_init(icm20948_t *icm20948);



#endif
