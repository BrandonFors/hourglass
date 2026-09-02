#ifndef KALMAN_PITCH_ROLL_H
#define KALMAN_PITCH_ROLL_H

#include <math.h>
#include "filter_macros.h"


typedef struct{
    // pitch
    float theta_rad;
    // roll
    float phi_rad;

    // measurement uncertainty 
    float P[4];
    // process noise (diagonal matrix)
    // values in array are from the diagonal of this theoretical matrix
    float Q[2];
    // measurement noise
    // values are in a column
    float R[3];
} kalman_pitch_roll_t;

void kalman_pitch_roll_init(kalman_pitch_roll_t *kal, float Pinit, float Q, float R);
void kalman_pitch_roll_predict(kalman_pitch_roll_t *kal, float *gyro_rps, float T);
void kalman_pitch_roll_estimate(kalman_pitch_roll_t *kal, float *acc_mps2);

#endif