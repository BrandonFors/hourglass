#ifndef COMP_PITCH_ROLL_H
#define COMP_PITCH_ROLL_H


typedef struct{
    // pitch
    float theta_rad;
    // roll
    float phi_rad;

    // alpha to determine which sensor is favored 
    // low alpha -> gyro favored
    // high alpha -> accelerometer favored
    float alpha;
} comp_pitch_roll_t;

void comp_pitch_roll_init(comp_pitch_roll_t *com, float alpha);
void comp_pitch_roll_predict(comp_pitch_roll_t *com, float *gyro_rps, float *acc_mps2, float T);

#endif