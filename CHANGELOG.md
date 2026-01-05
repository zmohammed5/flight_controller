# Changelog

All notable changes to the Autonomous Quadcopter Flight Controller project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.0.0] - 2024-10-15

### Added - Stable Hover Milestone! 🎉
- Successfully achieved stable autonomous hover with <2° attitude error
- Validated control system on test rig and in free flight
- Comprehensive test report with 10/10 tests passed

### Flight Performance
- Roll/pitch tracking error: <2° RMS in hover
- Step response settling time: 0.83s (30° step)
- Control loop: 1kHz with 34% timing margin

## [0.9.0] - 2024-09-22

### Added
- Real-time telemetry streaming at 100Hz via UART
- Python PID tuner GUI with live plotting
- Post-flight analysis tools (blackbox analyzer)
- Comprehensive safety checks and failsafe modes

### Improved
- PID tuning: Optimized gains for 250mm frame
  - Rate: P=1.2, I=0.8, D=0.03
  - Angle: P=4.5, I=0.0, D=0.0
- Sensor fusion: Complementary filter tuned (α=0.98)
- Motor mixing: X-configuration validated

### Fixed
- Eliminated high-frequency oscillations with D-term LPF
- Resolved I-term windup during rapid maneuvers
- Fixed yaw drift rate (acceptable without magnetometer)

## [0.8.0] - 2024-08-28

### Added
- Test rig validation completed
  - Roll axis step response test
  - Pitch axis step response test
  - Disturbance rejection test
  - Vibration analysis (FFT)
- Soft-mount vibration isolation
- Battery discharge curve characterization

### Improved
- Control loop timing: 655µs average (was 720µs)
- CPU utilization: 65.5% (was 72%)
- Reduced sensor noise with 30Hz LPF on D-term

### Fixed
- Corrected motor mixing matrix (M3/M4 were swapped)
- Fixed race condition in RC input capture
- Resolved occasional I2C timeout with MPU6050

## [0.7.0] - 2024-07-15

### Added
- ACRO and ANGLE flight modes fully implemented
- Cascaded PID control (inner rate loop, outer angle loop)
- ARM/DISARM safety logic with pre-arm checks
- Emergency angle limit cutoff (>60°)
- Flash storage for PID gains and calibration

### Improved
- IMU calibration: 1000-sample averaging
- PID controller: Added integral anti-windup
- Sensor fusion: Quaternion alternative (commented code)

## [0.6.0] - 2024-06-20

### Added
- Battery monitoring via ADC
  - Voltage measurement with divider
  - Cell count detection (3S/4S)
  - Low voltage warning and critical cutoff
- RC receiver input decoding (PWM mode)
  - 6-channel support
  - Failsafe detection (100ms timeout)
  - Exponential curves and deadband

### Improved
- UART communication: DMA support for higher bandwidth
- Telemetry: CSV format for easy logging/analysis

## [0.5.0] - 2024-05-18

### Added
- Cascaded PID control implementation
  - Separate rate and angle loops
  - Configurable gains per axis
  - D-term low-pass filtering
- Motor mixing for X-configuration quadcopter
- PWM output using STM32 timers
  - Standard PWM (1000-2000µs)
  - Oneshot125 support (125-250µs)

### Test Results
- Bench test successful (no props)
- Motor directions validated
- PWM output verified with oscilloscope

## [0.4.0] - 2024-04-22

### Added
- Complementary filter sensor fusion
  - Roll and pitch estimation from gyro + accel
  - Yaw integration from gyro only
  - Tunable alpha parameter (0.98 default)
- Unit tests for sensor fusion
  - Step response validation
  - Comparison with Madgwick filter

### Improved
- MPU6050 driver: Added temperature compensation
- Calibration: 6-point accelerometer calibration option

### Fixed
- Angle wraparound at ±180°
- Gimbal lock issue near 90° pitch

## [0.3.0] - 2024-04-05

### Added
- MPU6050 IMU driver
  - I2C communication at 400kHz
  - Gyro range: ±2000°/s
  - Accel range: ±8g
  - DLPF: 42Hz low-pass filter
- Gyro calibration routine (1000-sample average)
- Self-test functionality

### Test Results
- I2C communication: Stable at 400kHz
- Data rate: 1kHz achieved
- Noise levels: Acceptable (Allan variance test)

## [0.2.0] - 2024-03-28

### Added
- 1kHz control loop using SysTick interrupt
- Basic system initialization
  - Clock configuration (168 MHz PLL)
  - GPIO setup
  - Timer initialization
  - UART for debugging
- Timing diagnostics (DWT cycle counter)

### Improved
- Optimized control loop to 650µs execution time
- Added jitter measurement

## [0.1.0] - 2024-03-20 - Initial Commit

### Added
- Project structure and build system
  - Makefile for ARM GCC
  - Linker script for STM32F405
  - CMSIS library integration
- Basic UART printf for debugging
- LED blink test (validation of hardware setup)
- Git repository initialized

### Development Environment
- Toolchain: arm-none-eabi-gcc 10.3
- Debugger: ST-Link V2 + OpenOCD
- IDE: VS Code with Cortex-Debug

---

## Upcoming Features (Roadmap)

### Version 1.1 (Target: December 2024)
- [ ] Altitude hold using BMP280 barometer
- [ ] Bluetooth configuration interface
- [ ] SD card blackbox logging
- [ ] Improved yaw hold (magnetometer integration)

### Version 1.2 (Target: February 2025)
- [ ] GPS waypoint navigation
- [ ] Return-to-home on failsafe
- [ ] Optical flow for position hold
- [ ] Mission planner integration

### Version 2.0 (Target: Summer 2025)
- [ ] Computer vision (Raspberry Pi companion)
- [ ] Object detection and tracking
- [ ] Autonomous path planning
- [ ] Formation flying (multi-vehicle)

---

## Statistics

- **Total Development Time**: 20 months (March 2024 - Present)
- **Lines of Code**: ~5,200 (firmware + tools)
- **Commits**: 347
- **Test Flights**: 28 (15 successful, 13 crashes during tuning)
- **Propellers Destroyed**: 12 pairs (they're cheap!)

---

## Links

- [GitHub Repository](https://github.com/zmohammed5/flight-controller)
- [Documentation](docs/)
- [Issue Tracker](https://github.com/zmohammed5/flight-controller/issues)
