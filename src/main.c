/**
 * @file main.c
 * @author Zeke Mohammed
 * @date March 2024
 * @brief Main control loop for quadcopter flight controller
 *
 * This file contains the main control loop that runs at 1kHz, integrating
 * sensor fusion, PID control, motor mixing, and safety systems.
 *
 * Control Flow:
 * 1. SysTick interrupt triggers at 1kHz
 * 2. Read IMU data (gyro + accel)
 * 3. Run sensor fusion (complementary filter)
 * 4. Update PID controllers (rate + angle loops)
 * 5. Motor mixing and PWM output
 * 6. Safety checks
 * 7. Telemetry transmission
 *
 * @version 1.0
 */

#include "system_config.h"
#include "mpu6050.h"
#include "sensor_fusion.h"
#include "pid.h"
#include "motor_control.h"
#include "uart_comm.h"
#include "rc_input.h"
#include "battery_monitor.h"
#include "flash_storage.h"
#include "safety.h"
#include <string.h>
#include <stdio.h>

// ============================================================================
// Global Variables
// ============================================================================

// System state (defined here, extern in system_config.h)
system_state_t g_system_state = {0};

// IMU data structures
static mpu6050_data_t imu_data;
static sensor_fusion_state_t fusion_state;

// PID controllers
static pid_controller_t pid_roll_rate;
static pid_controller_t pid_pitch_rate;
static pid_controller_t pid_yaw_rate;
static pid_controller_t pid_roll_angle;
static pid_controller_t pid_pitch_angle;

// Motor commands (0-1000)
static float motor_commands[4];

// RC inputs (microseconds)
static rc_data_t rc_data;

// Battery monitoring
static float battery_voltage;

// Setpoints from RC or autonomous controller
static float roll_angle_setpoint = 0.0f;
static float pitch_angle_setpoint = 0.0f;
static float yaw_rate_setpoint = 0.0f;
static float throttle_command = 0.0f;

// Timing variables
static volatile bool control_loop_flag = false;
static uint32_t loop_start_time_us = 0;
static uint32_t loop_execution_time_us = 0;

// Telemetry counter
static uint16_t telemetry_counter = 0;

// ============================================================================
// Function Prototypes
// ============================================================================

static void system_init(void);
static void clock_config(void);
static void gpio_init(void);
static void timer_init(void);
static void systick_init(void);
static void control_loop(void);
static void process_rc_inputs(void);
static void update_controllers(void);
static void safety_checks(void);
static void send_telemetry(void);
static void led_update(void);
static uint32_t micros(void);

// ============================================================================
// Main Function
// ============================================================================

/**
 * @brief Main entry point
 * @return Never returns
 */
int main(void) {
    // Initialize system
    system_init();

    // Print startup message
    uart_printf("========================================\r\n");
    uart_printf("Autonomous Flight Controller v1.0\r\n");
    uart_printf("Build Date: " __DATE__ " " __TIME__ "\r\n");
    uart_printf("Author: Zeke Mohammed\r\n");
    uart_printf("========================================\r\n");
    uart_printf("MCU: STM32F405 @ %lu MHz\r\n", MCU_CLOCK_HZ / 1000000);
    uart_printf("Flash: %u KB, RAM: %u KB\r\n", MCU_FLASH_KB, MCU_RAM_KB);
    uart_printf("Control Loop: %u Hz\r\n", CONTROL_LOOP_FREQ_HZ);
    uart_printf("========================================\r\n\n");

    // Initialize MPU6050 IMU
    uart_printf("Initializing MPU6050 IMU... ");
    if (mpu6050_init() == MPU6050_OK) {
        uart_printf("OK\r\n");
    } else {
        uart_printf("FAILED!\r\n");
        g_system_state.errors.error_bits.imu_error = 1;
    }

    // Calibrate gyroscope (must be stationary!)
    uart_printf("Calibrating gyroscope (keep still)... ");
    if (mpu6050_calibrate_gyro() == MPU6050_OK) {
        uart_printf("OK\r\n");
    } else {
        uart_printf("FAILED!\r\n");
    }

    // Initialize sensor fusion
    uart_printf("Initializing sensor fusion... ");
    sensor_fusion_init(&fusion_state);
    uart_printf("OK\r\n");

    // Initialize PID controllers with default gains
    uart_printf("Initializing PID controllers... ");
    pid_init(&pid_roll_rate, PID_ROLL_RATE_KP, PID_ROLL_RATE_KI, PID_ROLL_RATE_KD,
             CONTROL_LOOP_DT_S, -PID_RATE_OUTPUT_LIMIT, PID_RATE_OUTPUT_LIMIT);
    pid_init(&pid_pitch_rate, PID_PITCH_RATE_KP, PID_PITCH_RATE_KI, PID_PITCH_RATE_KD,
             CONTROL_LOOP_DT_S, -PID_RATE_OUTPUT_LIMIT, PID_RATE_OUTPUT_LIMIT);
    pid_init(&pid_yaw_rate, PID_YAW_RATE_KP, PID_YAW_RATE_KI, PID_YAW_RATE_KD,
             CONTROL_LOOP_DT_S, -PID_RATE_OUTPUT_LIMIT, PID_RATE_OUTPUT_LIMIT);
    pid_init(&pid_roll_angle, PID_ROLL_ANGLE_KP, PID_ROLL_ANGLE_KI, PID_ROLL_ANGLE_KD,
             CONTROL_LOOP_DT_S, -PID_ANGLE_OUTPUT_LIMIT, PID_ANGLE_OUTPUT_LIMIT);
    pid_init(&pid_pitch_angle, PID_PITCH_ANGLE_KP, PID_PITCH_ANGLE_KI, PID_PITCH_ANGLE_KD,
             CONTROL_LOOP_DT_S, -PID_ANGLE_OUTPUT_LIMIT, PID_ANGLE_OUTPUT_LIMIT);
    uart_printf("OK\r\n");

    // Initialize motor control (all motors to minimum throttle)
    uart_printf("Initializing motor control... ");
    motor_control_init();
    uart_printf("OK\r\n");

    // Initialize RC input
    uart_printf("Initializing RC receiver... ");
    rc_input_init();
    uart_printf("OK\r\n");

    // Initialize battery monitor
    uart_printf("Initializing battery monitor... ");
    battery_monitor_init();
    battery_voltage = battery_get_voltage();
    uart_printf("OK (%.2fV, %uS)\r\n", battery_voltage, battery_get_cell_count());

    // Load configuration from flash
    uart_printf("Loading configuration from flash... ");
    if (flash_load_config() == FLASH_OK) {
        uart_printf("OK\r\n");
    } else {
        uart_printf("Using defaults\r\n");
    }

    uart_printf("\r\nSystem ready. ARM to fly.\r\n");
    uart_printf("SAFETY: Always test on bench before flight!\r\n\r\n");

    g_system_state.initialized = true;

    // Main loop - wait for interrupt-driven control loop
    while (1) {
        // Check if control loop flag is set by SysTick interrupt
        if (control_loop_flag) {
            control_loop_flag = false;

            // Execute control loop
            control_loop();

            // Update status LEDs
            led_update();
        }

        // Background tasks (low priority, run when idle)
        // - Process UART commands
        // - Update flash if config changed
        // - etc.
    }

    return 0; // Never reached
}

// ============================================================================
// Control Loop (1kHz)
// ============================================================================

/**
 * @brief Main control loop executed at 1kHz
 *
 * This function performs:
 * 1. Sensor reading and fusion
 * 2. PID control updates
 * 3. Motor mixing and output
 * 4. Safety monitoring
 * 5. Telemetry transmission
 */
static void control_loop(void) {
    loop_start_time_us = micros();

    // Increment loop counter
    g_system_state.loop_counter++;

    // ========================================================================
    // Step 1: Read IMU Data
    // ========================================================================

    if (mpu6050_read_all(&imu_data) != MPU6050_OK) {
        g_system_state.errors.error_bits.sensor_timeout = 1;
        // Use last valid data (don't update fusion)
        return;
    }

    // ========================================================================
    // Step 2: Sensor Fusion (Complementary Filter)
    // ========================================================================

    sensor_fusion_update(&fusion_state, &imu_data, CONTROL_LOOP_DT_S);

    // Extract current angles and rates
    float roll_angle = fusion_state.roll_deg;
    float pitch_angle = fusion_state.pitch_deg;
    float yaw_angle = fusion_state.yaw_deg;
    float roll_rate = imu_data.gyro_x_dps;   // °/s
    float pitch_rate = imu_data.gyro_y_dps;
    float yaw_rate = imu_data.gyro_z_dps;

    // ========================================================================
    // Step 3: Process RC Inputs
    // ========================================================================

    process_rc_inputs();

    // ========================================================================
    // Step 4: Update PID Controllers
    // ========================================================================

    if (g_system_state.armed) {
        update_controllers();
    } else {
        // Disarmed: reset all PIDs and set motors to minimum
        pid_reset(&pid_roll_rate);
        pid_reset(&pid_pitch_rate);
        pid_reset(&pid_yaw_rate);
        pid_reset(&pid_roll_angle);
        pid_reset(&pid_pitch_angle);

        motor_commands[0] = 0.0f;
        motor_commands[1] = 0.0f;
        motor_commands[2] = 0.0f;
        motor_commands[3] = 0.0f;
    }

    // ========================================================================
    // Step 5: Motor Mixing and Output
    // ========================================================================

    motor_set_commands(motor_commands);

    // Only update motors at motor update rate (400 Hz = every 2.5 loops, round to 3)
    static uint8_t motor_divider = 0;
    if (++motor_divider >= MOTOR_UPDATE_DIVIDER) {
        motor_divider = 0;
        motor_update();  // Write PWM outputs to ESCs
    }

    // ========================================================================
    // Step 6: Safety Checks
    // ========================================================================

    safety_checks();

    // ========================================================================
    // Step 7: Telemetry Transmission (at reduced rate)
    // ========================================================================

    telemetry_counter++;
    if (telemetry_counter >= TELEMETRY_DIVIDER) {
        telemetry_counter = 0;
        send_telemetry();
    }

    // ========================================================================
    // Step 8: Timing Diagnostics
    // ========================================================================

    loop_execution_time_us = micros() - loop_start_time_us;

    // Update system uptime (every 1000 loops = 1 second)
    if (g_system_state.loop_counter % 1000 == 0) {
        g_system_state.uptime_ms = g_system_state.loop_counter;
    }
}

// ============================================================================
// RC Input Processing
// ============================================================================

/**
 * @brief Process RC receiver inputs and generate setpoints
 */
static void process_rc_inputs(void) {
    // Read RC channels
    rc_read_channels(&rc_data);

    // Check for RC signal loss
    if (!rc_data.signal_valid) {
        g_system_state.errors.error_bits.rc_lost = 1;
        g_system_state.flight_mode = FLIGHT_MODE_FAILSAFE;
        return;
    } else {
        g_system_state.errors.error_bits.rc_lost = 0;
    }

    // Read throttle (always direct mapping)
    throttle_command = MAP(rc_data.channels[RC_CHANNEL_THROTTLE],
                           RC_MIN_PULSE_US, RC_MAX_PULSE_US,
                           MOTOR_MIN_COMMAND, MOTOR_MAX_COMMAND);

    // Read flight mode switch (AUX1)
    if (rc_data.channels[RC_CHANNEL_MODE] < RC_MID_PULSE_US) {
        g_system_state.flight_mode = FLIGHT_MODE_ACRO;
    } else {
        g_system_state.flight_mode = FLIGHT_MODE_ANGLE;
    }

    // Read arm/disarm switch (AUX2)
    bool arm_switch = (rc_data.channels[RC_CHANNEL_ARM] > RC_MID_PULSE_US);

    // Arming logic
    if (arm_switch && !g_system_state.armed) {
        // Attempt to arm (safety checks in safety.c)
        if (safety_arm_check()) {
            g_system_state.armed = true;
            uart_printf("ARMED\r\n");
        }
    } else if (!arm_switch && g_system_state.armed) {
        // Disarm
        g_system_state.armed = false;
        uart_printf("DISARMED\r\n");
    }

    // Generate setpoints based on flight mode
    if (g_system_state.flight_mode == FLIGHT_MODE_ACRO) {
        // ACRO mode: Direct rate control
        // Map stick to ±400°/s for roll/pitch, ±200°/s for yaw
        float roll_stick = MAP(rc_data.channels[RC_CHANNEL_ROLL],
                               RC_MIN_PULSE_US, RC_MAX_PULSE_US, -1.0f, 1.0f);
        float pitch_stick = MAP(rc_data.channels[RC_CHANNEL_PITCH],
                                RC_MIN_PULSE_US, RC_MAX_PULSE_US, -1.0f, 1.0f);
        float yaw_stick = MAP(rc_data.channels[RC_CHANNEL_YAW],
                              RC_MIN_PULSE_US, RC_MAX_PULSE_US, -1.0f, 1.0f);

        // Apply deadband
        if (roll_stick > -0.05f && roll_stick < 0.05f) roll_stick = 0.0f;
        if (pitch_stick > -0.05f && pitch_stick < 0.05f) pitch_stick = 0.0f;
        if (yaw_stick > -0.05f && yaw_stick < 0.05f) yaw_stick = 0.0f;

        // Apply expo
        roll_stick = roll_stick * roll_stick * roll_stick * RC_EXPO +
                     roll_stick * (1.0f - RC_EXPO);
        pitch_stick = pitch_stick * pitch_stick * pitch_stick * RC_EXPO +
                      pitch_stick * (1.0f - RC_EXPO);

        // Scale to rate setpoint
        roll_angle_setpoint = roll_stick * 400.0f;  // ±400°/s
        pitch_angle_setpoint = pitch_stick * 400.0f;
        yaw_rate_setpoint = yaw_stick * 200.0f;     // ±200°/s
    } else if (g_system_state.flight_mode == FLIGHT_MODE_ANGLE) {
        // ANGLE mode: Angle control (self-leveling)
        // Map stick to ±45° for roll/pitch
        roll_angle_setpoint = MAP(rc_data.channels[RC_CHANNEL_ROLL],
                                  RC_MIN_PULSE_US, RC_MAX_PULSE_US, -45.0f, 45.0f);
        pitch_angle_setpoint = MAP(rc_data.channels[RC_CHANNEL_PITCH],
                                   RC_MIN_PULSE_US, RC_MAX_PULSE_US, -45.0f, 45.0f);
        yaw_rate_setpoint = MAP(rc_data.channels[RC_CHANNEL_YAW],
                                RC_MIN_PULSE_US, RC_MAX_PULSE_US, -200.0f, 200.0f);

        // Apply deadband to angle setpoints
        if (roll_angle_setpoint > -2.0f && roll_angle_setpoint < 2.0f) roll_angle_setpoint = 0.0f;
        if (pitch_angle_setpoint > -2.0f && pitch_angle_setpoint < 2.0f) pitch_angle_setpoint = 0.0f;
    }
}

// ============================================================================
// Controller Update
// ============================================================================

/**
 * @brief Update cascaded PID controllers
 *
 * Outer loop (angle) runs first to generate rate setpoints,
 * then inner loop (rate) generates motor commands.
 */
static void update_controllers(void) {
    float roll_rate_setpoint, pitch_rate_setpoint;

    // Get current state from sensor fusion
    float roll_angle = fusion_state.roll_deg;
    float pitch_angle = fusion_state.pitch_deg;
    float roll_rate = imu_data.gyro_x_dps;
    float pitch_rate = imu_data.gyro_y_dps;
    float yaw_rate = imu_data.gyro_z_dps;

    if (g_system_state.flight_mode == FLIGHT_MODE_ANGLE) {
        // Outer loop: Angle control
        roll_rate_setpoint = pid_update(&pid_roll_angle, roll_angle_setpoint, roll_angle);
        pitch_rate_setpoint = pid_update(&pid_pitch_angle, pitch_angle_setpoint, pitch_angle);
    } else {
        // ACRO mode: Direct rate setpoints (angle setpoints are actually rates in ACRO)
        roll_rate_setpoint = roll_angle_setpoint;  // (confusing naming, but works)
        pitch_rate_setpoint = pitch_angle_setpoint;
    }

    // Inner loop: Rate control (always runs)
    float roll_output = pid_update(&pid_roll_rate, roll_rate_setpoint, roll_rate);
    float pitch_output = pid_update(&pid_pitch_rate, pitch_rate_setpoint, pitch_rate);
    float yaw_output = pid_update(&pid_yaw_rate, yaw_rate_setpoint, yaw_rate);

    // Motor mixing for X-configuration
    // Motor layout (view from top):
    //   3(FL)    1(FR)
    //      \  X  /
    //       \  /
    //       / \
    //      /  X \
    //   2(RL)    4(RR)
    //
    // Roll  increases M1,M4 decreases M2,M3
    // Pitch increases M1,M3 decreases M2,M4
    // Yaw   increases M1,M2 decreases M3,M4

    motor_commands[0] = throttle_command + roll_output + pitch_output + yaw_output;  // M1 (FR)
    motor_commands[1] = throttle_command - roll_output - pitch_output + yaw_output;  // M2 (RL)
    motor_commands[2] = throttle_command - roll_output + pitch_output - yaw_output;  // M3 (FL)
    motor_commands[3] = throttle_command + roll_output - pitch_output - yaw_output;  // M4 (RR)

    // Constrain motor commands
    for (int i = 0; i < 4; i++) {
        motor_commands[i] = CONSTRAIN(motor_commands[i], MOTOR_MIN_COMMAND, MOTOR_MAX_COMMAND);
    }
}

// ============================================================================
// Safety Checks
// ============================================================================

/**
 * @brief Perform safety checks every loop
 *
 * Monitors:
 * - Angle limits (emergency cutoff)
 * - Battery voltage
 * - RC signal timeout
 * - Sensor health
 */
static void safety_checks(void) {
    // Check angle limits
    if (fusion_state.roll_deg > SAFETY_MAX_ROLL_ANGLE ||
        fusion_state.roll_deg < -SAFETY_MAX_ROLL_ANGLE ||
        fusion_state.pitch_deg > SAFETY_MAX_PITCH_ANGLE ||
        fusion_state.pitch_deg < -SAFETY_MAX_PITCH_ANGLE) {

        g_system_state.errors.error_bits.angle_limit = 1;
        g_system_state.armed = false;  // Emergency disarm
        uart_printf("EMERGENCY: Angle limit exceeded!\r\n");
    }

    // Check battery voltage (every 100 loops = 100ms)
    if (g_system_state.loop_counter % 100 == 0) {
        battery_voltage = battery_get_voltage();

        float critical_voltage = BATTERY_CELL_MIN_V * BATTERY_NUM_CELLS;
        float warning_voltage = BATTERY_CELL_WARN_V * BATTERY_NUM_CELLS;

        if (battery_voltage < critical_voltage) {
            g_system_state.errors.error_bits.low_battery = 1;
            g_system_state.armed = false;  // Emergency disarm
            uart_printf("CRITICAL: Low battery! (%.2fV)\r\n", battery_voltage);
        } else if (battery_voltage < warning_voltage) {
            g_system_state.errors.error_bits.low_battery = 1;
            // Warning only, don't disarm
        }
    }

    // If any critical error, ensure motors are stopped
    if (g_system_state.errors.all_errors != 0 && g_system_state.armed) {
        motor_emergency_stop();
        g_system_state.armed = false;
    }
}

// ============================================================================
// Telemetry
// ============================================================================

/**
 * @brief Send telemetry data via UART (at 100 Hz)
 */
static void send_telemetry(void) {
    // Simple CSV format for easy parsing
    uart_printf("%lu,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.0f,%.0f,%.0f,%.0f,%.2f,%d\r\n",
                g_system_state.uptime_ms,
                fusion_state.roll_deg,
                fusion_state.pitch_deg,
                fusion_state.yaw_deg,
                imu_data.gyro_x_dps,
                imu_data.gyro_y_dps,
                imu_data.gyro_z_dps,
                motor_commands[0],
                motor_commands[1],
                motor_commands[2],
                motor_commands[3],
                battery_voltage,
                g_system_state.armed ? 1 : 0);
}

// ============================================================================
// LED Status Indicators
// ============================================================================

/**
 * @brief Update status LEDs
 * - Heartbeat LED: 1Hz blink when running
 * - Armed LED: Solid when armed
 * - Error LED: Blinks when errors present
 */
static void led_update(void) {
    static uint16_t led_counter = 0;
    led_counter++;

    // Heartbeat LED (1 Hz = toggle every 500ms = every 500 loops)
    if (led_counter % 500 == 0) {
        GPIO_TOGGLE(LED_GPIO_PORT, LED_STATUS_PIN);
    }

    // Armed LED
    if (g_system_state.armed) {
        GPIO_SET(LED_GPIO_PORT, LED_ARMED_PIN);
    } else {
        GPIO_RESET(LED_GPIO_PORT, LED_ARMED_PIN);
    }

    // Error LED (fast blink 5Hz when error)
    if (g_system_state.errors.all_errors != 0) {
        if (led_counter % 100 == 0) {
            GPIO_TOGGLE(LED_GPIO_PORT, LED_ERROR_PIN);
        }
    } else {
        GPIO_RESET(LED_GPIO_PORT, LED_ERROR_PIN);
    }
}

// ============================================================================
// System Initialization
// ============================================================================

/**
 * @brief Initialize all system peripherals
 */
static void system_init(void) {
    // Configure system clock (168 MHz for STM32F405)
    clock_config();

    // Initialize GPIO
    gpio_init();

    // Initialize timers for PWM
    timer_init();

    // Initialize UART for telemetry
    uart_init(115200);

    // Initialize SysTick for 1kHz control loop
    systick_init();

    // Initialize watchdog
    // watchdog_init(); // TODO: Enable in production

    // Clear system state
    memset(&g_system_state, 0, sizeof(system_state_t));
}

// ============================================================================
// Clock Configuration
// ============================================================================

/**
 * @brief Configure system clock to 168 MHz using PLL
 *
 * External crystal: 8 MHz
 * PLL configuration: 8 MHz / 4 * 168 / 2 = 168 MHz
 */
static void clock_config(void) {
    // Enable HSE (external oscillator)
    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY));

    // Configure PLL: 8 MHz / 4 * 168 / 2 = 168 MHz
    RCC->PLLCFGR = (4 << RCC_PLLCFGR_PLLM_Pos) |
                   (168 << RCC_PLLCFGR_PLLN_Pos) |
                   (0 << RCC_PLLCFGR_PLLP_Pos) |  // PLLP = 2
                   RCC_PLLCFGR_PLLSRC_HSE;

    // Enable PLL
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY));

    // Configure flash latency for 168 MHz
    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    // Select PLL as system clock
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);

    // Update SystemCoreClock variable
    SystemCoreClock = 168000000;
}

// Placeholder implementations (to be fully implemented in other files)
static void gpio_init(void) { /* GPIO initialization */ }
static void timer_init(void) { /* Timer initialization for PWM */ }
static void systick_init(void) { /* SysTick at 1kHz */ }

/**
 * @brief Microsecond timestamp function
 * @return Current time in microseconds
 */
static uint32_t micros(void) {
    // Implementation using DWT cycle counter or SysTick
    return (g_system_state.loop_counter * 1000) + (SysTick->VAL / (SystemCoreClock / 1000000));
}

// ============================================================================
// Interrupt Handlers
// ============================================================================

/**
 * @brief SysTick interrupt handler - triggers control loop at 1kHz
 */
void SysTick_Handler(void) {
    control_loop_flag = true;
}
