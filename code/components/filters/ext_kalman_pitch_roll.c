#include <stdio.h>
#include <math.h>
#include "ext_kalman_pitch_roll.h"

//based on extended kalman filter lectures from phil's lab

// kalman pitch and roll algorithm that is used to reduce noise in pitch and roll estimates
// uses gyro and accelerometer 
// Prediction step is tied to gyro
// Estimation step is tied to accelerometer
// If you rapidly twist the imu in the air, the filter sometimes thinks it's upside down => gymbal lock

void kalman_pitch_roll_init(kalman_pitch_roll_t *kal, float Pinit, float Q, float R){
    //initialize estimated values
    kal->theta_rad = 0.0f;
    kal->phi_rad = 0.0f;

    printf("%f\n\r", Pinit);
    // initialize probability
    kal->P[0] = Pinit; kal->P[1] = 0.0f;
    kal->P[2] = 0.0f;  kal->P[3] = Pinit;

    //initialize measurement noise
    kal->Q[0] = Q;  kal->Q[1] = Q;
    //initialize sensor noise
    kal->R[0] = R;  kal->R[1] = R;  kal->R[2] = R;
}

/****
 * Prediction step
 * Using body rates to euler rates model for f(x,u) <- nonlinear state transition function
 * changes dynamically based on gyro readings to affect what our model's state prediction
 * math has been double checked
 */
void kalman_pitch_roll_predict(kalman_pitch_roll_t *kal, float *gyro_rps, float T){
    /* Take store gyro measurements in p q and r (body rates of gyro) */
    // printf("%f\n", T);
    float p = gyro_rps[0]; // roll rad/s
    float q = gyro_rps[1]; // pitch rad/s
    float r = gyro_rps[2]; // yaw rad/s
    // printf("%f, %f, %f\n\r", p, q, r);

    /* Compute common trig terms with parts of previous estimated state as input */
    float sin_phi = sinf(kal->phi_rad);
    float cos_phi = cosf(kal->phi_rad);
    float tan_theta = tanf(kal->theta_rad);
    // printf("%f, %f, %f\n\r", sin_phi, cos_phi, tan_theta);

    /* x+ = x- + T*f(x,u) */
    // f(x,u) is comprised of equations for phi and theta dependant on current phi and theta along with body rates from gyro
    // we get our new state estimate
    kal->phi_rad = (kal->phi_rad + T * (p + tan_theta * (q * sin_phi + r * cos_phi)));
    kal->theta_rad = (kal->theta_rad + T * ( q * cos_phi - r * sin_phi));

    // correct keep measurements in the bounds of -PI -> PI
    if(kal->phi_rad >= M_PI) kal->phi_rad -= 2*M_PI;
    else if(kal->phi_rad <= -M_PI) kal->phi_rad += 2*M_PI;
    if(kal->theta_rad >= M_PI) kal->theta_rad -= 2*M_PI;
    else if(kal->theta_rad <= -M_PI) kal->theta_rad += 2*M_PI;

    // printf("%f, %f\n\r", kal->phi_rad, kal->theta_rad);

    /* Recompute trig terms using new state estimate*/
    sin_phi = sinf(kal->phi_rad);
    cos_phi = cosf(kal->phi_rad);
    float sin_theta = sinf(kal->theta_rad);
    float cos_theta = cosf(kal->theta_rad);
    tan_theta = sin_theta / cos_theta;

    /* Compute Jacobians -> use matlab or octave to get these equations and prevent human error */
    float A[4] = {
        tan_theta*(q*cos_phi - r*sin_phi), (r*cos_phi+q*sin_phi)*(tan_theta*tan_theta + 1.0f),
        -r*cos_phi - q*sin_phi, 0.0f
    };
    // printf("A Matrix: %f, %f, %f, %f\n\r", A[0], A[1], A[2], A[3]);


    /* Update covariance matrix P+ = P- + T*(A*P- + P-*A' + Q)*/
    // terms including A[3] are removed as this is 0
    float Ptmp[4] = { 
        T*(kal->Q[0] + 2.0f*A[0]*kal->P[0] + A[1]*kal->P[1] + A[1]*kal->P[2]), T*(A[0]*kal->P[1] + A[2]*kal->P[0] + A[1]*kal->P[3] + A[3]*kal->P[1]),
        T*(A[0]*kal->P[2] + A[2]*kal->P[0] + A[1]*kal->P[3] + A[3]*kal->P[2]),  T*(kal->Q[1] + A[2]*kal->P[1] + A[2]*kal->P[2] + 2.0f*A[3]*kal->P[3])
    };
    // printf("P Matrix: %f, %f, %f, %f\n\r", Ptmp[0], Ptmp[1], Ptmp[2], Ptmp[3]);

    
    kal->P[0] = kal->P[0] + Ptmp[0]; 
    kal->P[1] = kal->P[1] + Ptmp[1]; 
    kal->P[2] = kal->P[2] + Ptmp[2]; 
    kal->P[3] = kal->P[3] + Ptmp[3]; 
    // printf("Pitch: %f Roll: %f\n\r", kal->theta_rad, kal->phi_rad);
    // printf("P Matrix: %f, %f, %f, %f\n\r", kal->P[0], kal->P[1], kal->P[2], kal->P[3]);


}

/******
 * Evauluation step
 * Inputs from accelerometer are used along with the model prediction to estimate theta and phi
 */
// takes input from accelerometer and estimates real pitch + roll
void kalman_pitch_roll_estimate(kalman_pitch_roll_t *kal, float *acc_mps2){
    float ax = acc_mps2[0];
    float ay = acc_mps2[1];
    float az = acc_mps2[2];

    /* Calculate common trig functions */
    float sin_phi = sinf(kal->phi_rad);
    float cos_phi = cosf(kal->phi_rad);
    float sin_theta = sinf(kal->theta_rad);
    float cos_theta = cosf(kal->theta_rad);

    float h[3] = {
        g*sin_theta, 
        g*(-cos_theta)*sin_phi,
        g*(-cos_theta)*cos_phi
    };

    float C[6] = {
        0.0f,          g*cos_theta,
        -g*cos_phi*cos_theta, g*sin_phi*sin_theta,
        g*cos_theta*sin_phi, g*cos_phi*sin_theta,
    };
    
    /* Calculate kalman gain K */
    /*  K = P*C'*inv(C*P*C'+R)  */
    /* G = C*P*C'+R */

    float G[9] = {
        kal->P[3]*C[1]*C[1] + kal->R[0],                          C[1]*C[2]*kal->P[2] + C[1]*C[3]*kal->P[3],                          C[1]*C[4]*kal->P[2] + C[1]*C[5]*kal->P[3],
        C[1]*(C[2]*kal->P[1] + C[3]*kal->P[3]), kal->R[1] + C[2]*(C[2]*kal->P[0] + C[3]*kal->P[2]) + C[3]*(C[2]*kal->P[1] + C[3]*kal->P[3]),      C[4]*(C[2]*kal->P[0] + C[3]*kal->P[2]) + C[5]*(C[2]*kal->P[1] + C[3]*kal->P[3]),
        C[1]*(C[4]*kal->P[1] + C[5]*kal->P[3]),      C[2]*(C[4]*kal->P[0] + C[5]*kal->P[2]) + C[3]*(C[4]*kal->P[1] + C[5]*kal->P[3]), kal->R[2] + C[4]*(C[4]*kal->P[0] + C[5]*kal->P[2]) + C[5]*(C[4]*kal->P[1] + C[5]*kal->P[3])
        
    };
    float G_determinant_inverse = 1.0f / (G[0]*G[4]*G[8] - G[0]*G[5]*G[7] - G[1]*G[3]*G[8] + G[1]*G[5]*G[6] + G[2]*G[3]*G[7] - G[2]*G[4]*G[6]);

    float Ginv[9] = {
        (G[4]*G[8] - G[5]*G[7])*G_determinant_inverse, -(G[1]*G[8] - G[2]*G[7])*G_determinant_inverse,  (G[1]*G[5] - G[2]*G[4])*G_determinant_inverse,
        -(G[3]*G[8] - G[5]*G[6])*G_determinant_inverse,  (G[0]*G[8] - G[2]*G[6])*G_determinant_inverse, -(G[0]*G[5] - G[2]*G[3])*G_determinant_inverse,
        (G[3]*G[7] - G[4]*G[6])*G_determinant_inverse, -(G[0]*G[7] - G[1]*G[6])*G_determinant_inverse,  (G[0]*G[4] - G[1]*G[3])*G_determinant_inverse,
 
    };

    float K[6] = {
        Ginv[3]*(C[2]*kal->P[0] + C[3]*kal->P[1]) + Ginv[6]*(C[4]*kal->P[0] + C[5]*kal->P[1]) + C[1]*Ginv[0]*kal->P[1], Ginv[4]*(C[2]*kal->P[0] + C[3]*kal->P[1]) + Ginv[7]*(C[4]*kal->P[0] + C[5]*kal->P[1]) + C[1]*Ginv[1]*kal->P[1], Ginv[5]*(C[2]*kal->P[0] + C[3]*kal->P[1]) + Ginv[8]*(C[4]*kal->P[0] + C[5]*kal->P[1]) + C[1]*Ginv[2]*kal->P[1],
        Ginv[3]*(C[2]*kal->P[2] + C[3]*kal->P[3]) + Ginv[6]*(C[4]*kal->P[2] + C[5]*kal->P[3]) + C[1]*Ginv[0]*kal->P[3], Ginv[4]*(C[2]*kal->P[2] + C[3]*kal->P[3]) + Ginv[7]*(C[4]*kal->P[2] + C[5]*kal->P[3]) + C[1]*Ginv[1]*kal->P[3], Ginv[5]*(C[2]*kal->P[2] + C[3]*kal->P[3]) + Ginv[8]*(C[4]*kal->P[2] + C[5]*kal->P[3]) + C[1]*Ginv[2]*kal->P[3],
    };
    /* Update covariance matrix P++ = (I - K*C) * P+ */

    float Ptemp[4];
    Ptemp[0] = kal->P[0];
    Ptemp[1] = kal->P[1];
    Ptemp[2] = kal->P[2];
    Ptemp[3] = kal->P[3];
    
    kal->P[0] = - Ptemp[0]*(C[2]*K[1] + C[4]*K[2] - 1.0f) - Ptemp[2]*(C[1]*K[0] + C[3]*K[1] + C[5]*K[2]); 
    kal->P[1] = - Ptemp[1]*(C[2]*K[1] + C[4]*K[2] - 1.0f) - Ptemp[3]*(C[1]*K[0] + C[3]*K[1] + C[5]*K[2]);
    kal->P[2] = - Ptemp[0]*(C[2]*K[4] + C[4]*K[5]) - Ptemp[2]*(C[1]*K[3] + C[3]*K[4] + C[5]*K[5] - 1.0f); 
    kal->P[3] = - Ptemp[1]*(C[2]*K[4] + C[4]*K[5]) - Ptemp[3]*(C[1]*K[3] + C[3]*K[4] + C[5]*K[5] - 1.0f);


    /* Update state estimate x++ = x+ + K * (y - h) */

    kal->phi_rad = kal->phi_rad + K[0]*(ax - h[0]) + K[1]*(ay - h[1]) + K[2]*(az - h[2]);
    kal->theta_rad = kal->theta_rad + K[3]*(ax - h[0]) + K[4]*(ay - h[1]) + K[5]*(az - h[2]);

    // correct keep measurements in the bounds of -PI -> PI
    if(kal->phi_rad >= M_PI) kal->phi_rad -= 2*M_PI;
    else if(kal->phi_rad <= -M_PI) kal->phi_rad += 2*M_PI;
    if(kal->theta_rad >= M_PI) kal->theta_rad -= 2*M_PI;
    else if(kal->theta_rad <= -M_PI) kal->theta_rad += 2*M_PI;
}
