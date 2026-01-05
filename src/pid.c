/**
 * @file pid.c
 * @author Zeke Mohammed
 * @date March 2024
 * @brief Generic PID controller implementation with anti-windup and D-term filtering
 *
 * Features:
 * - Proportional, Integral, Derivative control
 * - Integral anti-windup (clamping)
 * - D-term low-pass filtering (reduces noise amplification)
 * - Output saturation
 * - Separate tracking of P, I, D components for tuning
 */

#include "pid.h"
#include "system_config.h"
#include <string.h>
#include <math.h>

// ============================================================================
// PID Controller Initialization
// ============================================================================

/**
 * @brief Initialize PID controller
 *
 * @param pid Pointer to PID controller structure
 * @param kp Proportional gain
 * @param ki Integral gain
 * @param kd Derivative gain
 * @param dt Sample period in seconds
 * @param output_min Minimum output value (saturation)
 * @param output_max Maximum output value (saturation)
 */
void pid_init(pid_controller_t *pid, float kp, float ki, float kd,
              float dt, float output_min, float output_max) {
    // Set gains
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    // Set configuration
    pid->dt = dt;
    pid->output_min = output_min;
    pid->output_max = output_max;
    pid->integral_limit = PID_INTEGRAL_LIMIT;

    // Calculate D-term low-pass filter coefficient
    // Alpha = dt / (dt + 1/(2*pi*fc))
    // For fc = 30 Hz, dt = 0.001s:
    float fc = PID_DTERM_LPF_CUTOFF_HZ;
    float rc = 1.0f / (2.0f * 3.14159265f * fc);
    pid->d_lpf_alpha = dt / (dt + rc);

    // Initialize state
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_derivative = 0.0f;

    pid->last_p_term = 0.0f;
    pid->last_i_term = 0.0f;
    pid->last_d_term = 0.0f;
    pid->last_output = 0.0f;
}

// ============================================================================
// PID Update
// ============================================================================

/**
 * @brief Update PID controller and calculate output
 *
 * @param pid Pointer to PID controller structure
 * @param setpoint Desired value
 * @param measurement Current measured value
 * @return Control output
 */
float pid_update(pid_controller_t *pid, float setpoint, float measurement) {
    // Calculate error
    float error = setpoint - measurement;

    // ========================================================================
    // Proportional Term
    // ========================================================================
    float p_term = pid->kp * error;

    // ========================================================================
    // Integral Term with Anti-Windup
    // ========================================================================
    pid->integral += error * pid->dt;

    // Anti-windup: Clamp integral
    if (pid->integral > pid->integral_limit) {
        pid->integral = pid->integral_limit;
    } else if (pid->integral < -pid->integral_limit) {
        pid->integral = -pid->integral_limit;
    }

    float i_term = pid->ki * pid->integral;

    // ========================================================================
    // Derivative Term with Low-Pass Filtering
    // ========================================================================

    // Calculate raw derivative
    float derivative_raw = (error - pid->prev_error) / pid->dt;

    // Apply low-pass filter to reduce noise amplification
    // Filtered derivative = alpha * raw + (1 - alpha) * prev_filtered
    float derivative_filtered = pid->d_lpf_alpha * derivative_raw +
                                (1.0f - pid->d_lpf_alpha) * pid->prev_derivative;

    float d_term = pid->kd * derivative_filtered;

    // Save filtered derivative for next iteration
    pid->prev_derivative = derivative_filtered;

    // ========================================================================
    // Total Output
    // ========================================================================
    float output = p_term + i_term + d_term;

    // Output saturation
    if (output > pid->output_max) {
        output = pid->output_max;
    } else if (output < pid->output_min) {
        output = pid->output_min;
    }

    // ========================================================================
    // State Update
    // ========================================================================
    pid->prev_error = error;

    // Store individual terms for debugging/tuning
    pid->last_p_term = p_term;
    pid->last_i_term = i_term;
    pid->last_d_term = d_term;
    pid->last_output = output;

    return output;
}

// ============================================================================
// PID Reset
// ============================================================================

/**
 * @brief Reset PID controller state (integral and derivative)
 *
 * Useful when switching modes or disarming to prevent integral windup
 *
 * @param pid Pointer to PID controller structure
 */
void pid_reset(pid_controller_t *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_derivative = 0.0f;
    pid->last_p_term = 0.0f;
    pid->last_i_term = 0.0f;
    pid->last_d_term = 0.0f;
    pid->last_output = 0.0f;
}

// ============================================================================
// Set PID Gains
// ============================================================================

/**
 * @brief Update PID gains (for runtime tuning)
 *
 * @param pid Pointer to PID controller structure
 * @param kp New proportional gain
 * @param ki New integral gain
 * @param kd New derivative gain
 */
void pid_set_gains(pid_controller_t *pid, float kp, float ki, float kd) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}
