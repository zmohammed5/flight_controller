/**
 * @file pid.h
 * @author Zeke Mohammed
 * @date March 2024
 * @brief Generic PID controller implementation
 */

#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    // PID gains
    float kp;
    float ki;
    float kd;

    // State variables
    float integral;
    float prev_error;
    float prev_derivative;

    // Configuration
    float dt;                   // Sample period (seconds)
    float output_min, output_max; // Output saturation limits
    float integral_limit;       // Anti-windup limit

    // D-term filtering
    float d_lpf_alpha;          // Low-pass filter coefficient for D term

    // Statistics
    float last_p_term;
    float last_i_term;
    float last_d_term;
    float last_output;
} pid_controller_t;

void pid_init(pid_controller_t *pid, float kp, float ki, float kd,
              float dt, float output_min, float output_max);
float pid_update(pid_controller_t *pid, float setpoint, float measurement);
void pid_reset(pid_controller_t *pid);
void pid_set_gains(pid_controller_t *pid, float kp, float ki, float kd);

#endif // PID_H
