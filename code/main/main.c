#include <stdio.h>
#include "hal.h"
#include "mpu6050.h"

#include "esp_log.h"


static const char *TAG = "MAIN";

MPU6050_t imu_data = {0};

void app_main(void)
{
    hal_init();
    MPU6050_Init();
    while(1){
        MPU6050_Read_All(&imu_data);
        printf("Ax: %lf, Ay: %lf, Az: %lf\n", imu_data.Ax, imu_data.Ay, imu_data.Az);
        printf("Gx: %lf, Gy: %lf, Gz: %lf\n", imu_data.Gx, imu_data.Gy, imu_data.Gz);
        printf("AngleX: %lf, AngleY: %lf\n", imu_data.KalmanAngleX, imu_data.KalmanAngleY);
        hal_delay_ms(250);
    }
}