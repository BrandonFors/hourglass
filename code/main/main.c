#include <stdio.h>
#include "hal.h"
#include "mpu6050.h"
#include "icm20948.h"
#include "low_pass.h"
#include "ext_kalman_pitch_roll.h"
#include "comp_pitch_roll.h"

#include "esp_log.h"


#define LPF_GYRO_ALPHA 0.01f
#define LPF_ACC_ALPHA 0.10f

#define COMP_ALPHA 0.5f

#define T_BOTH_MS 10.0f

#define KALMAN_P_INIT 0.1f
#define KALMAN_Q 0.001f
#define KALMAN_R 0.011f

#define T_GYRO_MS 10.0f
#define T_ACC_MS 100.0f


MPU6050_t imu_data = {0};

icm20948_t icm20948 = {0};

float gyro_data[3] = {0};
float acc_data[3] = {0};

low_pass_t Ax_filter = {0};
low_pass_t Ay_filter = {0};
low_pass_t Az_filter = {0};
low_pass_t Gx_filter = {0};
low_pass_t Gy_filter = {0};
low_pass_t Gz_filter = {0};


kalman_pitch_roll_t kalman_pitch_roll = {0};

comp_pitch_roll_t comp_pitch_roll = {0};

void run_ext_kalman_pitch_roll(){
    //initialize kalman filter
    kalman_pitch_roll_init(&kalman_pitch_roll, KALMAN_P_INIT, KALMAN_Q, KALMAN_R);
    uint32_t next_gyro_read_ms = 0;
    uint32_t next_acc_read_ms = 0;
    while(1){
        if(next_gyro_read_ms <= hal_get_time_ms()){
            next_gyro_read_ms = hal_get_time_ms() + T_GYRO_MS;

            //get unfiltered readings in rad/s
            MPU6050_Read_Gyro(&imu_data);
            //feed readings through low pass filter
            // readings are translated to NED conventions as the MPU6050 adopts ENU
            // You can use the right hand rule to intuitively get these translations
            // the right hand "screw" rule is upheld/used
            // note that another valid translation is this config but with the first two lines also negated
            // same transformation is applied to the accelerometer readings aswell
            gyro_data[0] = low_pass_step(&Gy_filter, imu_data.Gy);
            gyro_data[1] = low_pass_step(&Gx_filter, imu_data.Gx);
            gyro_data[2] = -low_pass_step(&Gz_filter, imu_data.Gz);
            kalman_pitch_roll_predict(&kalman_pitch_roll, gyro_data, T_GYRO_MS/1000);
            // printf("%f, %f, %f\n\r", imu_data.Gx, imu_data.Gy, imu_data.Gz);
            // printf("%f, %f, %f\n\r", gyro_data[0], gyro_data[1], gyro_data[2]);
            // printf("Pitch: %f Roll: %f\n\r", kalman_pitch_roll.theta_rad, kalman_pitch_roll.phi_rad);

        }
        if(next_acc_read_ms <= hal_get_time_ms()){
            next_acc_read_ms = hal_get_time_ms() + T_ACC_MS;
            MPU6050_Read_Accel(&imu_data);
            // Again, these translations are used to convert to NED coordinates from ENU
            // The covention here is that an axis will read -9.8 (1g) when pointing down to allign with what
            // Not sure whether expecting -9.8 or 9.8 when an axis is pointed in the direction of gravity is convention
            acc_data[0] = low_pass_step(&Ay_filter, imu_data.Ay);
            acc_data[1] = low_pass_step(&Ax_filter, imu_data.Ax);
            acc_data[2] = -low_pass_step(&Az_filter, imu_data.Az);
            kalman_pitch_roll_estimate(&kalman_pitch_roll, acc_data);
            // printf("%f, %f, %f\n\r", imu_data.Ax, imu_data.Ay, imu_data.Az);
            // printf("%f, %f, %f\n\r", acc_data[0], acc_data[1], acc_data[2]);
            printf("Pitch: %f Roll: %f\n\r", kalman_pitch_roll.theta_rad, kalman_pitch_roll.phi_rad);
        }
    }
}

void run_comp_pitch_roll(){
    //initialize complimentary filter
    comp_pitch_roll_init(&comp_pitch_roll, COMP_ALPHA);

    uint32_t next_read_ms = 0;
        while(1){
        if(next_read_ms <= hal_get_time_ms()){
            next_read_ms = hal_get_time_ms() + T_BOTH_MS;

            //get unfiltered readings in rad/s
            MPU6050_Read_Gyro(&imu_data);
            //feed readings through low pass filter
            gyro_data[0] = low_pass_step(&Gx_filter, imu_data.Gx);
            gyro_data[1] = low_pass_step(&Gy_filter, imu_data.Gy);
            gyro_data[2] = low_pass_step(&Gz_filter, imu_data.Gz);
            MPU6050_Read_Accel(&imu_data);
            acc_data[0] = low_pass_step(&Ax_filter, imu_data.Ax);
            acc_data[1] = low_pass_step(&Ay_filter, imu_data.Ay);
            acc_data[2] = low_pass_step(&Az_filter, imu_data.Az);
            comp_pitch_roll_predict(&comp_pitch_roll, gyro_data, acc_data, T_BOTH_MS/1000);
            // printf("%f, %f, %f\n\r", imu_data.Ax, imu_data.Ay, imu_data.Az);
            // printf("%f, %f, %f\n\r", acc_data[0], acc_data[1], acc_data[2]);
            // printf("%f, %f, %f\n\r", imu_data.Gx, imu_data.Gy, imu_data.Gz);
            // printf("%f, %f, %f\n\r", gyro_data[0], gyro_data[1], gyro_data[2]);
            printf("Pitch: %f Roll: %f\n\r", comp_pitch_roll.theta_rad, comp_pitch_roll.phi_rad);

        }
    }
}

void app_main(void)
{
    hal_init();
    icm20948_register(&icm20948, hal_spi_set_icm_cs, hal_spi_transmit, hal_spi_receive);
    hal_delay_ms(5000);
    icm20948_init(&icm20948);
    // initialize low pass filters for imu data
    low_pass_init(&Gx_filter, LPF_GYRO_ALPHA);
    low_pass_init(&Gy_filter, LPF_GYRO_ALPHA);
    low_pass_init(&Gz_filter, LPF_GYRO_ALPHA);

    low_pass_init(&Ax_filter, LPF_ACC_ALPHA);
    low_pass_init(&Ay_filter, LPF_ACC_ALPHA);
    low_pass_init(&Az_filter, LPF_ACC_ALPHA);

    while(1){}

}
