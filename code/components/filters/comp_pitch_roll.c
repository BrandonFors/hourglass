#include <stdio.h>
#include <stdint.h>
#include <math.h>

#include "filter_macros.h"
#include "comp_pitch_roll.h"

void comp_pitch_roll_init(comp_pitch_roll_t *com, float alpha){
    com->theta_rad = 0.0f;
    com->phi_rad = 0.0f;

    com->alpha = alpha;
}



void comp_pitch_roll_predict(comp_pitch_roll_t *com, float *gyro_rps, float *acc_mps2, float T){
    float p = gyro_rps[0];
    float q = gyro_rps[1];
    float r = gyro_rps[2];

    float ax = acc_mps2[0];
    float ay = acc_mps2[1];
    float az = acc_mps2[2];

    float sin_phi = sinf(com->phi_rad);
    float cos_phi = sinf(com->phi_rad);
    float tan_theta = tanf(com->theta_rad);

    // gives us rad/s
    float gyro_phi = p + q * sin_phi * tan_theta + r * cos_phi * tan_theta;
    float gyro_theta = q * cos_phi + r * -sin_phi;

    // printf("%f, %f\n", gyro_phi, gyro_theta);

    float acc_phi = atan2f(ay, az);
    // float acc_theta = asinf(ax/g);
    float acc_theta = atan2f(ax, sqrt(ay * ay + az * az));

    // printf("%f, %f\n", acc_phi, acc_theta);

    com->phi_rad = acc_phi * com->alpha + (1.0f - com->alpha) * (com->phi_rad + T * gyro_phi);
    com->theta_rad = acc_theta * com->alpha + (1.0f - com->alpha) * (com->theta_rad + T * gyro_theta);

    // printf("%f, %f\n", com->phi_rad, com->theta_rad);
}
