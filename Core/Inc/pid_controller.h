#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

typedef struct {
    // Controller Gains
    float Kp;
    float Ki;
    float Kd;

    // Tuning Limits (anti-windup and actuator limits)
    float max_integral;
    float max_output;
    float min_output;

    // Low-pass filter coefficient for derivative term (d_filter)
    // Cut-off frequency filter: 0.0 (no filter) to 1.0 (full filter)
    float d_filter_coeff;

    // Controller State
    float prev_error;
    float integral;
    float prev_derivative;
} PID_Controller_t;

/**
 * @brief Initializes a PID controller with specific tuning parameters.
 */
void PID_Init(PID_Controller_t* pid, float kp, float ki, float kd, float max_i, float min_out, float max_out, float filter);

/**
 * @brief Computes the PID control variable based on target setpoint and current reading.
 * @param pid Pointer to the controller structure.
 * @param setpoint Target state value.
 * @param measurement Current measured state value.
 * @param dt Time delta since the last computation (seconds).
 * @return Controller output signal.
 */
float PID_Compute(PID_Controller_t* pid, float setpoint, float measurement, float dt);

/**
 * @brief Resets the integral accumulator and derivative states to avoid jump starts.
 */
void PID_Reset(PID_Controller_t* pid);

#endif // PID_CONTROLLER_H
