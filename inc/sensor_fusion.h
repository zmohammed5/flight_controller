/**
 * @file sensor_fusion.h
 * @author Zeke Mohammed
 * @date March 2024
 * @brief Complementary filter for attitude estimation
 */

#ifndef SENSOR_FUSION_H
#define SENSOR_FUSION_H

#include "mpu6050.h"
#include <stdint.h>

typedef struct {
    float roll_deg;     // Roll angle in degrees
    float pitch_deg;    // Pitch angle in degrees
    float yaw_deg;      // Yaw angle in degrees (integrated from gyro only)

    float roll_rate;    // Roll rate in °/s
    float pitch_rate;   // Pitch rate in °/s
    float yaw_rate;     // Yaw rate in °/s
} sensor_fusion_state_t;

void sensor_fusion_init(sensor_fusion_state_t *state);
void sensor_fusion_update(sensor_fusion_state_t *state, const mpu6050_data_t *imu, float dt);

#endif // SENSOR_FUSION_H
