/**
 * @file system_config.h
 * @author Zeke Mohammed
 * @date March 2024
 * @brief Central configuration file for flight controller
 *
 * This file contains all hardware definitions, pin assignments, timing parameters,
 * and tunable constants for the flight controller system.
 */

#ifndef SYSTEM_CONFIG_H
#define SYSTEM_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

// ============================================================================
// Hardware Configuration
// ============================================================================

/**
 * Target MCU Selection
 * Uncomment one of the following
 */
#define STM32F405RGT6       // 168MHz, 1MB Flash, 192KB RAM (recommended)
// #define STM32F411CEU6    // 100MHz, 512KB Flash, 128KB RAM (budget option)

#ifdef STM32F405RGT6
    #define MCU_CLOCK_HZ    168000000UL    // 168 MHz
    #define MCU_FLASH_KB    1024
    #define MCU_RAM_KB      192
#elif defined(STM32F411CEU6)
    #define MCU_CLOCK_HZ    100000000UL    // 100 MHz
    #define MCU_FLASH_KB    512
    #define MCU_RAM_KB      128
#else
    #error "No MCU defined! Please select STM32F405RGT6 or STM32F411CEU6"
#endif

// ============================================================================
// Control Loop Timing
// ============================================================================

#define CONTROL_LOOP_FREQ_HZ    1000    // 1 kHz main control loop (1ms period)
#define CONTROL_LOOP_DT_S       0.001f  // Loop period in seconds
#define MOTOR_UPDATE_FREQ_HZ    400     // ESC update rate (400 Hz)
#define TELEMETRY_FREQ_HZ       100     // Telemetry transmission rate

// Derived timing constants
#define CONTROL_LOOP_PERIOD_US  (1000000 / CONTROL_LOOP_FREQ_HZ)
#define MOTOR_UPDATE_DIVIDER    (CONTROL_LOOP_FREQ_HZ / MOTOR_UPDATE_FREQ_HZ)  // 2.5, round to 3
#define TELEMETRY_DIVIDER       (CONTROL_LOOP_FREQ_HZ / TELEMETRY_FREQ_HZ)     // 10

// ============================================================================
// GPIO Pin Assignments (STM32F405)
// ============================================================================

// --- Motor PWM Outputs (TIM1, TIM2) ---
#define MOTOR1_PIN          GPIO_PIN_8      // PA8  - TIM1_CH1 (Front Right)
#define MOTOR1_GPIO_PORT    GPIOA
#define MOTOR2_PIN          GPIO_PIN_9      // PA9  - TIM1_CH2 (Rear Left)
#define MOTOR2_GPIO_PORT    GPIOA
#define MOTOR3_PIN          GPIO_PIN_10     // PA10 - TIM1_CH3 (Front Left)
#define MOTOR3_GPIO_PORT    GPIOA
#define MOTOR4_PIN          GPIO_PIN_11     // PA11 - TIM1_CH4 (Rear Right)
#define MOTOR4_GPIO_PORT    GPIOA

// --- I2C1 for IMU (MPU6050) ---
#define I2C_SCL_PIN         GPIO_PIN_6      // PB6 - I2C1_SCL
#define I2C_SCL_GPIO_PORT   GPIOB
#define I2C_SDA_PIN         GPIO_PIN_7      // PB7 - I2C1_SDA
#define I2C_SDA_GPIO_PORT   GPIOB

// --- UART1 for Telemetry ---
#define UART_TX_PIN         GPIO_PIN_6      // PB6 - USART1_TX
#define UART_TX_GPIO_PORT   GPIOB
#define UART_RX_PIN         GPIO_PIN_7      // PB7 - USART1_RX
#define UART_RX_GPIO_PORT   GPIOB

// --- RC Receiver Input (TIM3 Input Capture) ---
#define RC_CH1_PIN          GPIO_PIN_6      // PC6 - TIM3_CH1 (Roll)
#define RC_CH2_PIN          GPIO_PIN_7      // PC7 - TIM3_CH2 (Pitch)
#define RC_CH3_PIN          GPIO_PIN_8      // PC8 - TIM3_CH3 (Throttle)
#define RC_CH4_PIN          GPIO_PIN_9      // PC9 - TIM3_CH4 (Yaw)
#define RC_GPIO_PORT        GPIOC

// --- ADC for Battery Monitoring ---
#define BATTERY_ADC_PIN     GPIO_PIN_0      // PA0 - ADC1_IN0
#define BATTERY_GPIO_PORT   GPIOA

// --- Status LEDs ---
#define LED_STATUS_PIN      GPIO_PIN_13     // PC13 - Heartbeat LED
#define LED_ARMED_PIN       GPIO_PIN_14     // PC14 - Armed indicator
#define LED_ERROR_PIN       GPIO_PIN_15     // PC15 - Error indicator
#define LED_GPIO_PORT       GPIOC

// --- Buzzer ---
#define BUZZER_PIN          GPIO_PIN_12     // PB12 - Buzzer output
#define BUZZER_GPIO_PORT    GPIOB

// ============================================================================
// Sensor Configuration (MPU6050)
// ============================================================================

#define MPU6050_I2C_ADDR            0x68    // Default I2C address (AD0 = LOW)
#define MPU6050_I2C_SPEED_HZ        400000  // 400 kHz (fast mode)

// Sensor ranges
#define MPU6050_GYRO_RANGE          2000    // ±2000 °/s
#define MPU6050_ACCEL_RANGE         8       // ±8 g
#define MPU6050_DLPF_CFG            3       // 42 Hz low-pass filter

// Conversion factors (calculated from datasheet)
#define GYRO_LSB_PER_DEG_S          16.4f   // For ±2000 °/s range
#define ACCEL_LSB_PER_G             4096.0f // For ±8g range

// Calibration
#define GYRO_CALIBRATION_SAMPLES    1000    // Number of samples for calibration
#define ACCEL_CALIBRATION_SAMPLES   1000

// ============================================================================
// Sensor Fusion Configuration
// ============================================================================

#define COMPLEMENTARY_FILTER_ALPHA  0.98f   // Weight for gyro (0.98 = 98% gyro, 2% accel)
#define GYRO_INTEGRATION_DT         CONTROL_LOOP_DT_S

// Angle limits (degrees)
#define MAX_ANGLE_DEGREES           60.0f   // Emergency cutoff if exceeded
#define MAX_ANGLE_FOR_ARM           5.0f    // Must be level to arm

// ============================================================================
// PID Controller Configuration
// ============================================================================

// --- Roll Rate PID (Inner Loop) ---
#define PID_ROLL_RATE_KP            1.2f
#define PID_ROLL_RATE_KI            0.8f
#define PID_ROLL_RATE_KD            0.03f

// --- Pitch Rate PID (Inner Loop) ---
#define PID_PITCH_RATE_KP           1.2f
#define PID_PITCH_RATE_KI           0.8f
#define PID_PITCH_RATE_KD           0.03f

// --- Yaw Rate PID (Inner Loop) ---
#define PID_YAW_RATE_KP             1.5f
#define PID_YAW_RATE_KI             0.5f
#define PID_YAW_RATE_KD             0.0f    // Typically no D term for yaw

// --- Roll Angle PID (Outer Loop, ANGLE mode only) ---
#define PID_ROLL_ANGLE_KP           4.5f
#define PID_ROLL_ANGLE_KI           0.0f    // Typically no I term for angle
#define PID_ROLL_ANGLE_KD           0.0f

// --- Pitch Angle PID (Outer Loop, ANGLE mode only) ---
#define PID_PITCH_ANGLE_KP          4.5f
#define PID_PITCH_ANGLE_KI          0.0f
#define PID_PITCH_ANGLE_KD          0.0f

// PID Limits
#define PID_RATE_OUTPUT_LIMIT       500.0f  // Max output from rate PID (arbitrary units)
#define PID_ANGLE_OUTPUT_LIMIT      400.0f  // Max rate setpoint from angle PID (°/s)
#define PID_INTEGRAL_LIMIT          250.0f  // Anti-windup limit

// D-term filtering
#define PID_DTERM_LPF_CUTOFF_HZ     30.0f   // Low-pass filter for D term (reduce noise)

// ============================================================================
// Motor Mixing Configuration
// ============================================================================

// Motor directions (for X-configuration quadcopter)
// View from top:
//      FRONT
//   3 ↻     ↺ 1
//      \ X /
//       \|/
//       /|\
//      / X \
//   2 ↺     ↻ 4
//      REAR
//
// Motor numbering:
// Motor 1: Front-Right (CW)
// Motor 2: Rear-Left (CW)
// Motor 3: Front-Left (CCW)
// Motor 4: Rear-Right (CCW)

#define MOTOR_MIXING_X_CONFIG       1       // X-configuration (vs + configuration)

// Throttle limits (PWM microseconds)
#define MOTOR_MIN_THROTTLE_US       1000    // Minimum PWM pulse (motor stopped)
#define MOTOR_MAX_THROTTLE_US       2000    // Maximum PWM pulse (full throttle)
#define MOTOR_IDLE_THROTTLE_US      1100    // Idle throttle when armed
#define MOTOR_ARM_THROTTLE_US       1000    // Throttle during arming sequence

// Motor command limits (internal units before PWM mapping)
#define MOTOR_MIN_COMMAND           0.0f
#define MOTOR_MAX_COMMAND           1000.0f

// ============================================================================
// ESC Protocol Configuration
// ============================================================================

/**
 * ESC Protocol Selection
 * Uncomment one of the following:
 */
#define ESC_PROTOCOL_STANDARD_PWM   // 1000-2000µs @ 400Hz (default, most compatible)
// #define ESC_PROTOCOL_ONESHOT125   // 125-250µs @ 400Hz (lower latency)

#ifdef ESC_PROTOCOL_STANDARD_PWM
    #define ESC_PWM_PERIOD_US       2500    // 400 Hz = 2500µs period
    #define ESC_MIN_PULSE_US        1000
    #define ESC_MAX_PULSE_US        2000
#elif defined(ESC_PROTOCOL_ONESHOT125)
    #define ESC_PWM_PERIOD_US       2500    // Still 400 Hz
    #define ESC_MIN_PULSE_US        125
    #define ESC_MAX_PULSE_US        250
#endif

// ============================================================================
// RC Receiver Configuration
// ============================================================================

#define RC_NUM_CHANNELS             6       // Number of RC channels

// Channel mapping
typedef enum {
    RC_CHANNEL_ROLL = 0,        // Aileron (right stick horizontal)
    RC_CHANNEL_PITCH,           // Elevator (right stick vertical)
    RC_CHANNEL_THROTTLE,        // Throttle (left stick vertical)
    RC_CHANNEL_YAW,             // Rudder (left stick horizontal)
    RC_CHANNEL_MODE,            // Flight mode switch (AUX1)
    RC_CHANNEL_ARM              // Arm/disarm switch (AUX2)
} rc_channel_t;

// RC signal parameters
#define RC_MIN_PULSE_US             1000    // Minimum RC pulse width
#define RC_MID_PULSE_US             1500    // Center stick position
#define RC_MAX_PULSE_US             2000    // Maximum RC pulse width

#define RC_DEADBAND_US              20      // Deadband around center (±20µs)
#define RC_FAILSAFE_TIMEOUT_MS      100     // Signal loss timeout

// RC rates and expo
#define RC_ROLL_RATE                1.0f    // Roll sensitivity multiplier
#define RC_PITCH_RATE               1.0f    // Pitch sensitivity multiplier
#define RC_YAW_RATE                 1.0f    // Yaw sensitivity multiplier
#define RC_EXPO                     0.3f    // Exponential curve (0-1, 0=linear)

// ============================================================================
// Battery Monitoring Configuration
// ============================================================================

#define BATTERY_NUM_CELLS           3       // 3S LiPo (11.1V nominal)
#define BATTERY_CELL_MAX_V          4.2f    // Fully charged cell voltage
#define BATTERY_CELL_NOM_V          3.7f    // Nominal cell voltage
#define BATTERY_CELL_MIN_V          3.3f    // Critical low voltage
#define BATTERY_CELL_WARN_V         3.5f    // Warning threshold

// ADC configuration (voltage divider: 12.6V max → 3.3V ADC)
#define BATTERY_ADC_DIVIDER         3.82f   // R1=10kΩ, R2=3.6kΩ → ratio = 3.82
#define BATTERY_ADC_RESOLUTION      4096    // 12-bit ADC
#define BATTERY_ADC_VREF            3.3f    // ADC reference voltage

// Voltage calculation: V_battery = (ADC_value / 4096) * 3.3V * 3.82
#define BATTERY_VOLTAGE_SCALE       (BATTERY_ADC_VREF * BATTERY_ADC_DIVIDER / BATTERY_ADC_RESOLUTION)

// ============================================================================
// Flight Modes
// ============================================================================

typedef enum {
    FLIGHT_MODE_ACRO = 0,       // Acrobatic (rate control only)
    FLIGHT_MODE_ANGLE,          // Self-leveling (angle control)
    FLIGHT_MODE_HORIZON,        // Hybrid (future)
    FLIGHT_MODE_FAILSAFE        // Emergency mode (signal loss)
} flight_mode_t;

// ============================================================================
// Safety Configuration
// ============================================================================

// Arming safety checks
#define SAFETY_REQUIRE_LEVEL        true    // Must be level to arm
#define SAFETY_REQUIRE_LOW_THROTTLE true    // Throttle must be low to arm
#define SAFETY_REQUIRE_RC_SIGNAL    true    // RC signal must be present

// Emergency limits
#define SAFETY_MAX_ROLL_ANGLE       60.0f   // Emergency cutoff (degrees)
#define SAFETY_MAX_PITCH_ANGLE      60.0f
#define SAFETY_MAX_ROLL_RATE        500.0f  // Emergency cutoff (°/s)
#define SAFETY_MAX_PITCH_RATE       500.0f
#define SAFETY_MAX_YAW_RATE         400.0f

// Watchdog timer
#define WATCHDOG_TIMEOUT_MS         100     // System watchdog timeout

// ============================================================================
// Flash Storage Configuration
// ============================================================================

#define FLASH_CONFIG_SECTOR         11      // Use sector 11 (last sector) for config
#define FLASH_CONFIG_ADDR           0x080E0000  // Start address of sector 11

// Magic number for config validation
#define CONFIG_MAGIC_NUMBER         0xFC0419A5  // "FC" + date (2024-19 April)

// ============================================================================
// Debug Configuration
// ============================================================================

/**
 * Debug Features
 * Comment out for production builds
 */
// #define DEBUG_ENABLE_PRINTF          // Enable printf via UART
// #define DEBUG_ENABLE_TIMING_PINS     // Toggle GPIO for timing measurements
// #define DEBUG_LOG_IMU_RAW            // Log raw IMU data
// #define DEBUG_LOG_PID_TERMS          // Log P, I, D components separately

// ============================================================================
// Frame Geometry (for future advanced features)
// ============================================================================

#define FRAME_TYPE                  X_CONFIG
#define FRAME_WHEELBASE_MM          250     // Motor-to-motor distance (mm)
#define FRAME_ARM_LENGTH_MM         177     // Distance from center to motor (mm)
#define FRAME_MASS_G                450     // Total mass with battery (grams)

// Motor specifications (for thrust calculations)
#define MOTOR_KV                    2300    // Motor KV rating
#define MOTOR_MAX_CURRENT_A         20      // Max continuous current
#define PROP_SIZE_INCH              5       // Propeller diameter (inches)
#define PROP_PITCH_INCH             3       // Propeller pitch

// ============================================================================
// Macros and Helper Functions
// ============================================================================

// Math macros
#define DEG_TO_RAD(deg)             ((deg) * 0.017453292519943295f)
#define RAD_TO_DEG(rad)             ((rad) * 57.295779513082321f)
#define CONSTRAIN(x, min, max)      ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))
#define MAP(x, in_min, in_max, out_min, out_max) \
    (((x) - (in_min)) * ((out_max) - (out_min)) / ((in_max) - (in_min)) + (out_min))

// Timing macros
#define MILLIS_TO_SECONDS(ms)       ((ms) / 1000.0f)
#define MICROS_TO_SECONDS(us)       ((us) / 1000000.0f)

// ============================================================================
// System State Structure
// ============================================================================

typedef struct {
    // System status
    bool initialized;
    bool armed;
    uint32_t uptime_ms;
    uint32_t loop_counter;

    // Timing
    uint32_t last_loop_time_us;
    float loop_dt_s;

    // Current flight mode
    flight_mode_t flight_mode;

    // Error flags
    union {
        uint16_t all_errors;
        struct {
            uint16_t imu_error : 1;
            uint16_t sensor_timeout : 1;
            uint16_t rc_lost : 1;
            uint16_t low_battery : 1;
            uint16_t angle_limit : 1;
            uint16_t watchdog : 1;
            uint16_t reserved : 10;
        } error_bits;
    } errors;

} system_state_t;

// Global system state (extern, defined in main.c)
extern system_state_t g_system_state;

#endif // SYSTEM_CONFIG_H
