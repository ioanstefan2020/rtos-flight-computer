#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

typedef struct {
    float q_bias;       // Gyroscope bias estimation
    float rate;         // Unbiased angular rate estimation
    
    // State covariance matrix
    float P[2][2];      
    
    // Process noise covariance
    float Q_angle;      // Process noise covariance for accelerometer
    float Q_bias;       // Process noise covariance for gyroscope bias
    
    // Measurement noise covariance
    float R_measure;    // Measurement noise covariance for accelerometer
    
    // Estimated state
    float angle;        // Fused output angle (degrees)
} Kalman_t;

/**
 * @brief Initializes the Kalman filter structure with default tuning parameters.
 * @param k Pointer to the Kalman filter structure.
 */
void Kalman_Init(Kalman_t* k);

/**
 * @brief Performs the prediction and update steps of the Kalman Filter.
 * Fuses the gyroscope angular rate and accelerometer tilt angle.
 * @param k Pointer to the Kalman filter structure.
 * @param new_angle Measured angle from accelerometer (degrees).
 * @param new_rate Measured angular rate from gyroscope (degrees/second).
 * @param dt Time delta since the last step (seconds).
 * @return The estimated, filtered angle.
 */
float Kalman_Update(Kalman_t* k, float new_angle, float new_rate, float dt);

#endif // KALMAN_FILTER_H
