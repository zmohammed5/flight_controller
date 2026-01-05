/**
 * @file mpu6050.h
 * @author Zeke Mohammed
 * @date March 2024
 * @brief MPU6050 6-axis IMU driver header
 */

#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>

// MPU6050 I2C address (AD0 pin LOW)
#define MPU6050_ADDR            0x68

// MPU6050 Registers
#define MPU6050_REG_WHO_AM_I    0x75
#define MPU6050_REG_PWR_MGMT_1  0x6B
#define MPU6050_REG_CONFIG      0x1A
#define MPU6050_REG_GYRO_CONFIG 0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_TEMP_OUT_H  0x41
#define MPU6050_REG_GYRO_XOUT_H 0x43

// Return codes
typedef enum {
    MPU6050_OK = 0,
    MPU6050_ERROR_I2C,
    MPU6050_ERROR_TIMEOUT,
    MPU6050_ERROR_INVALID_ID
} mpu6050_status_t;

// MPU6050 data structure
typedef struct {
    // Raw values (16-bit signed)
    int16_t accel_x_raw, accel_y_raw, accel_z_raw;
    int16_t gyro_x_raw, gyro_y_raw, gyro_z_raw;
    int16_t temp_raw;

    // Converted values
    float accel_x_g, accel_y_g, accel_z_g;      // Acceleration in g
    float gyro_x_dps, gyro_y_dps, gyro_z_dps;   // Angular velocity in °/s
    float temp_c;                                // Temperature in °C

    // Calibration offsets
    float gyro_x_offset, gyro_y_offset, gyro_z_offset;
    float accel_x_offset, accel_y_offset, accel_z_offset;

    // Timestamp
    uint32_t timestamp_ms;
} mpu6050_data_t;

// Function prototypes
mpu6050_status_t mpu6050_init(void);
mpu6050_status_t mpu6050_read_all(mpu6050_data_t *data);
mpu6050_status_t mpu6050_calibrate_gyro(void);
mpu6050_status_t mpu6050_calibrate_accel(void);
void mpu6050_get_data(mpu6050_data_t *data);

#endif // MPU6050_H
