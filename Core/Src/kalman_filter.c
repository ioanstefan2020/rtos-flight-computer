#include "kalman_filter.h"

void Kalman_Init(Kalman_t* k) {
    k->angle = 0.0f;
    k->q_bias = 0.0f;
    k->rate = 0.0f;

    // noise tuning parameters
    k->Q_angle = 0.001f;   // accel noise
    k->Q_bias = 0.003f;    // gyro bias noise
    k->R_measure = 0.03f;  // measurement noise

    // covariance matrix
    k->P[0][0] = 0.0f;
    k->P[0][1] = 0.0f;
    k->P[1][0] = 0.0f;
    k->P[1][1] = 0.0f;
}

float Kalman_Update(Kalman_t* k, float new_angle, float new_rate, float dt) {
    // 1. predict
    k->rate = new_rate - k->q_bias;
    k->angle += dt * k->rate;

    // project covariance
    k->P[0][0] += dt * (dt * k->P[1][1] - k->P[0][1] - k->P[1][0] + k->Q_angle);
    k->P[0][1] -= dt * k->P[1][1];
    k->P[1][0] -= dt * k->P[1][1];
    k->P[1][1] += k->Q_bias * dt;

    // 2. correct
    float y = new_angle - k->angle; // innovation
    float S = k->P[0][0] + k->R_measure;

    // kalman gain
    float K[2];
    K[0] = k->P[0][0] / S;
    K[1] = k->P[1][0] / S;

    // update state
    k->angle += K[0] * y;
    k->q_bias += K[1] * y;

    // update covariance
    float P00_temp = k->P[0][0];
    float P01_temp = k->P[0][1];

    k->P[0][0] -= K[0] * P00_temp;
    k->P[0][1] -= K[0] * P01_temp;
    k->P[1][0] -= K[1] * P00_temp;
    k->P[1][1] -= K[1] * P01_temp;

    return k->angle;
}
