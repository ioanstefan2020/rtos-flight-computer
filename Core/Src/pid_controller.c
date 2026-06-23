#include "pid_controller.h"

void PID_Init(PID_Controller_t* pid, float kp, float ki, float kd, float max_i, float min_out, float max_out, float filter) {
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->max_integral = max_i;
    pid->min_output = min_out;
    pid->max_output = max_out;
    pid->d_filter_coeff = filter;

    PID_Reset(pid);
}

void PID_Reset(PID_Controller_t* pid) {
    pid->prev_error = 0.0f;
    pid->integral = 0.0f;
    pid->prev_derivative = 0.0f;
}

float PID_Compute(PID_Controller_t* pid, float setpoint, float measurement, float dt) {
    if (dt <= 0.0f) return 0.0f;

    float error = setpoint - measurement;

    // integral with simple anti-windup clamping
    pid->integral += error * dt;
    if (pid->integral > pid->max_integral) {
        pid->integral = pid->max_integral;
    } else if (pid->integral < -pid->max_integral) {
        pid->integral = -pid->max_integral;
    }

    // derivative with low pass noise filter
    float raw_derivative = (error - pid->prev_error) / dt;
    float filtered_derivative = (1.0f - pid->d_filter_coeff) * raw_derivative + 
                                 pid->d_filter_coeff * pid->prev_derivative;

    // sum terms
    float output = (pid->Kp * error) + 
                   (pid->Ki * pid->integral) + 
                   (pid->Kd * filtered_derivative);

    // limit output (actuator limit)
    if (output > pid->max_output) {
        output = pid->max_output;
    } else if (output < pid->min_output) {
        output = pid->min_output;
    }

    pid->prev_error = error;
    pid->prev_derivative = filtered_derivative;

    return output;
}
