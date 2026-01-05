/**
 * @file sensor_fusion.c
 * @author Zeke Mohammed
 * @date March 2024
 * @brief Complementary filter for attitude estimation
 *
 * Combines gyroscope (high-frequency, drifts) and accelerometer (low-frequency, noisy)
 * to produce accurate roll and pitch angles.
 *
 * Algorithm:
 * 1. Integrate gyro to predict angle (short-term accurate)
 * 2. Calculate angle from accelerometer (long-term accurate)
 * 3. Fuse using weighted average (98% gyro, 2% accel)
 *
 * Yaw angle is integrated from gyro only (no magnetometer in basic implementation)
 */

#include "sensor_fusion.h"
#include "system_config.h"
#include <math.h>

// ============================================================================
// Sensor Fusion Initialization
// ============================================================================

/**
 * @brief Initialize sensor fusion state
 *
 * @param state Pointer to sensor fusion state structure
 */
void sensor_fusion_init(sensor_fusion_state_t *state) {
    state->roll_deg = 0.0f;
    state->pitch_deg = 0.0f;
    state->yaw_deg = 0.0f;
    state->roll_rate = 0.0f;
    state->pitch_rate = 0.0f;
    state->yaw_rate = 0.0f;
}

// ============================================================================
// Sensor Fusion Update
// ============================================================================

/**
 * @brief Update attitude estimation using complementary filter
 *
 * @param state Pointer to sensor fusion state
 * @param imu Pointer to IMU data (gyro + accel)
 * @param dt Time step in seconds (typically 0.001s for 1kHz)
 */
void sensor_fusion_update(sensor_fusion_state_t *state, const mpu6050_data_t *imu, float dt) {
    // ========================================================================
    // Step 1: Gyro Integration (High-Pass Component)
    // ========================================================================

    // Get angular rates from gyro (already in °/s)
    float gyro_roll_rate = imu->gyro_x_dps;
    float gyro_pitch_rate = imu->gyro_y_dps;
    float gyro_yaw_rate = imu->gyro_z_dps;

    // Integrate gyro to predict angles
    float roll_gyro = state->roll_deg + gyro_roll_rate * dt;
    float pitch_gyro = state->pitch_deg + gyro_pitch_rate * dt;
    float yaw_gyro = state->yaw_deg + gyro_yaw_rate * dt;

    // ========================================================================
    // Step 2: Accelerometer Angle Calculation (Low-Pass Component)
    // ========================================================================

    // Get accelerometer measurements (in g)
    float ax = imu->accel_x_g;
    float ay = imu->accel_y_g;
    float az = imu->accel_z_g;

    // Calculate roll and pitch from accelerometer (assumes 1g gravity)
    // Roll: rotation around X-axis
    // roll = atan2(ay, sqrt(ax^2 + az^2))
    float roll_accel = atan2f(ay, sqrtf(ax * ax + az * az)) * RAD_TO_DEG;

    // Pitch: rotation around Y-axis
    // pitch = atan2(-ax, sqrt(ay^2 + az^2))
    float pitch_accel = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

    // Note: Yaw cannot be determined from accelerometer alone (requires magnetometer)

    // ========================================================================
    // Step 3: Complementary Filter (Sensor Fusion)
    // ========================================================================

    // Fuse gyro and accel using weighted average
    // Alpha = 0.98 means 98% trust in gyro (high-frequency), 2% in accel (low-frequency)
    float alpha = COMPLEMENTARY_FILTER_ALPHA;

    state->roll_deg = alpha * roll_gyro + (1.0f - alpha) * roll_accel;
    state->pitch_deg = alpha * pitch_gyro + (1.0f - alpha) * pitch_accel;

    // Yaw: integrate gyro only (drifts over time, needs magnetometer for correction)
    state->yaw_deg = yaw_gyro;

    // Wrap yaw to ±180 degrees
    if (state->yaw_deg > 180.0f) {
        state->yaw_deg -= 360.0f;
    } else if (state->yaw_deg < -180.0f) {
        state->yaw_deg += 360.0f;
    }

    // ========================================================================
    // Step 4: Store Angular Rates
    // ========================================================================

    state->roll_rate = gyro_roll_rate;
    state->pitch_rate = gyro_pitch_rate;
    state->yaw_rate = gyro_yaw_rate;
}
