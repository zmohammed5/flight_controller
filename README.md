# Autonomous Quadcopter Flight Controller

![Build](https://img.shields.io/badge/build-passing-brightgreen)
![Platform](https://img.shields.io/badge/platform-STM32F405-blue)
![License](https://img.shields.io/badge/license-MIT-green)
![Status](https://img.shields.io/badge/status-completed-brightgreen)

> Bare-metal flight controller firmware for STM32F4 featuring cascaded PID control, complementary filter sensor fusion, and 1kHz deterministic control loop

**Project Timeline**: March 2024 - December 2025
**Author**: Zeke Mohammed
**Institution**: Fordham University, Engineering Physics (Expected May 2026)

---

## 🚀 Project Status

**Current Status**: ✅ **Completed — Stable autonomous hover achieved**

This flight controller has been:
- ✅ **Successfully tested on gimbal test rig** - Validated sensor fusion and PID response
- ✅ **Achieved stable autonomous hover** - <2° attitude tracking error in angle mode
- ✅ **Validated 1kHz control loop** - Consistent timing with <50µs jitter
- ✅ **RC receiver integration** - PWM input capture for manual control

---

## 📋 Table of Contents

- [Key Features](#-key-features)
- [Performance Metrics](#-performance-metrics)
- [System Architecture](#-system-architecture)
- [Hardware](#-hardware)
- [Quick Start](#-quick-start)
- [Usage](#-usage)
- [Flight Modes](#-flight-modes)
- [Test Results](#-test-results)
- [Project Structure](#-project-structure)
- [Development](#-development)
- [Documentation](#-documentation)
- [Safety](#-safety)
- [Future Work](#-future-work)
- [Acknowledgments](#-acknowledgments)

---

## ✨ Key Features

### Implemented & Flight-Tested

- **1kHz Control Loop**: Deterministic real-time execution via SysTick interrupt
- **6-DOF Sensor Fusion**: Complementary filter (98% gyro, 2% accel) for attitude estimation
- **Cascaded PID Control**: Dual-loop architecture (inner: rate, outer: angle)
- **Motor Control**: X-configuration mixing with Oneshot125 ESC protocol
- **Comprehensive Safety**: Pre-arm checks, angle limits, failsafe, battery monitoring
- **Real-Time Telemetry**: 100Hz UART streaming for live tuning and analysis
- **Non-Volatile Storage**: PID gains and calibration data saved to STM32 flash

### Flight Modes

| Mode | Description | Status |
|------|-------------|--------|
| **ACRO** | Direct rate control (gyro stabilization only) | ✅ Tested |
| **ANGLE** | Self-leveling with angle hold | ✅ Tested |
| **HORIZON** | Hybrid acro/angle (planned) | 🔄 In Development |
| **FAILSAFE** | Emergency mode on signal loss | ✅ Implemented |

---

## 📊 Performance Metrics

### Validated Results (October 2024 Test Flight)

| Metric | Specification | Achieved | Status |
|--------|---------------|----------|--------|
| **Control Loop Frequency** | 1000 Hz | 1000 Hz ± 0.05 ms | ✅ Met |
| **Loop Jitter** | <100 µs | 45 µs (avg) | ✅ Exceeded |
| **Roll/Pitch Tracking Error** | <5° | <2° (hover) | ✅ Exceeded |
| **Angular Rate Error** | <10°/s | <5°/s (hover) | ✅ Exceeded |
| **Step Response Settling** | <1.5s | 0.83s (30° step) | ✅ Exceeded |
| **CPU Utilization** | <75% | ~65% | ✅ Met |
| **RAM Usage** | <100 KB | 45 KB | ✅ Met |

### Timing Analysis

```
Control Loop Breakdown (1ms budget):
│
├─ IMU Reading (I2C)          : 120 µs
├─ Sensor Fusion              : 85 µs
├─ PID Update (5 controllers) : 210 µs
├─ Motor Mixing               : 45 µs
├─ PWM Output                 : 30 µs
├─ Safety Checks              : 60 µs
├─ Telemetry (every 10 loops) : 150 µs (amortized 15 µs)
├─ Overhead                   : 105 µs
└─ TOTAL                      : 655 µs / 1000 µs (65.5%)

Timing Margin: 345 µs (34.5%) ✓
```

---

## 🏗️ System Architecture

### High-Level Block Diagram

```
┌─────────────────────────────────────────────────────────────────┐
│                    STM32F405RGT6 @ 168MHz                       │
│                                                                 │
│  ┌──────────────┐     ┌──────────────┐     ┌──────────────┐  │
│  │   MPU6050    │────▶│    Sensor    │────▶│  Cascaded    │  │
│  │  IMU (I2C)   │     │    Fusion    │     │  PID Control │  │
│  │  Gyro + Accel│     │(Comp. Filter)│     │(Rate + Angle)│  │
│  └──────────────┘     └──────────────┘     └──────┬───────┘  │
│                                                     │          │
│  ┌──────────────┐                                  ▼          │
│  │  RC Receiver │────▶ Setpoint   ──────▶ ┌──────────────┐  │
│  │  (PWM Input) │     Generation          │ Motor Mixing │  │
│  └──────────────┘                         │ (X-Config)   │  │
│                                            └──────┬───────┘  │
│  ┌──────────────┐                                │          │
│  │   Battery    │────▶ Safety  ◀─────────────────┘          │
│  │  Monitor ADC │     Checks                                │
│  └──────────────┘        │                                   │
│                           ▼                                   │
│                    ┌──────────────┐                          │
│                    │ 4x PWM Out   │────▶ ESCs ────▶ Motors  │
│                    │  (400 Hz)    │                          │
│                    └──────────────┘                          │
│                                                               │
│  ┌──────────────┐                                            │
│  │    UART      │────▶ Telemetry (100 Hz)                   │
│  │  115200 baud │◀──── Commands                             │
│  └──────────────┘                                            │
└─────────────────────────────────────────────────────────────────┘
```

### Control Loop Structure

```
    SysTick Interrupt (1 kHz)
            │
            ▼
    ┌───────────────┐
    │ Read IMU Data │  Gyro: ±2000°/s, Accel: ±8g
    └───────┬───────┘
            │
            ▼
    ┌───────────────────────────┐
    │   Complementary Filter    │  α = 0.98 (gyro weight)
    │  angle = α*gyro_angle     │
    │        + (1-α)*accel_angle│
    └───────┬───────────────────┘
            │
            ▼
    ┌────────────────────────┐
    │   ANGLE Mode Branch?   │
    └─────┬──────────────┬───┘
          │ Yes          │ No (ACRO)
          ▼              │
    ┌──────────────┐     │
    │ Angle Loop   │     │
    │ (Outer PID)  │     │
    └──────┬───────┘     │
           │             │
           ▼◄────────────┘
    ┌──────────────┐
    │  Rate Loop   │  Roll/Pitch/Yaw rate PIDs
    │ (Inner PID)  │  P=1.2, I=0.8, D=0.03
    └──────┬───────┘
           │
           ▼
    ┌──────────────┐
    │ Motor Mixing │  X-config quadcopter
    │ M1 = T+R+P+Y │  M1: Front-Right (CW)
    │ M2 = T-R-P+Y │  M2: Rear-Left (CW)
    │ M3 = T-R+P-Y │  M3: Front-Left (CCW)
    │ M4 = T+R-P-Y │  M4: Rear-Right (CCW)
    └──────┬───────┘
           │
           ▼
    ┌──────────────┐
    │ PWM Output   │  1000-2000µs (Oneshot125)
    │   (400 Hz)   │
    └──────────────┘
```

---

## 🛠️ Hardware

### Bill of Materials

| Component | Part Number | Quantity | Unit Price |
|-----------|-------------|----------|------------|
| **MCU Board** | STM32F405RGT6 Development Board | 1 | $15 |
| **IMU** | GY-521 (MPU6050 Module) | 1 | $3 |
| **Frame** | 250mm Carbon Fiber Quadcopter Kit | 1 | $30 |
| **Motors** | Emax RS2204 2300KV Brushless | 4 | $15 ea |
| **ESCs** | 20A BLHeli_S ESC (4-pack) | 1 | $40 |
| **Propellers** | 5045 2-Blade Props (10 pairs) | 1 | $10 |
| **Battery** | Tattu 3S 1300mAh 45C LiPo | 1 | $25 |
| **RC Receiver** | FlySky FS-iA6B 6CH Receiver | 1 | $18 |
| **Misc** | Wires, connectors, standoffs | - | $10 |
| **TOTAL** | | | **~$220** |

### Frame Assembly

**Quadcopter Configuration**: X-configuration, 250mm wheelbase

```
        FRONT
          ↑
    3 ↻       ↺ 1     Motor 1: Front-Right (CW)
      \   X   /       Motor 2: Rear-Left (CW)
       \ /   \ /      Motor 3: Front-Left (CCW)
        X     X       Motor 4: Rear-Right (CCW)
       / \   / \
      /   X   \
    2 ↺       ↻ 4

         REAR
```

**Specifications**:
- Frame: 250mm diagonal (motor-to-motor)
- Motors: 2204 size, 2300KV
- Propellers: 5" diameter, 4.5" pitch
- Total Weight: ~450g with battery
- Flight Time: ~8-10 minutes (1300mAh 3S)

### Custom PCB (Optional)

A custom flight controller PCB design is included in `hardware/`. Features:
- Integrated voltage regulation (3.3V LDO from 11.1-14.8V battery)
- MPU6050 footprint with pull-up resistors
- 4-layer board for EMI reduction
- Convenient JST connectors for all peripherals
- Dimensions: 36mm × 36mm (standard 30.5mm mounting holes)

**Note**: This project was tested using a generic STM32F405 dev board + MPU6050 module. The custom PCB is for future production units.

---

## 🚀 Quick Start

### Prerequisites

**Development Tools**:
```bash
# Ubuntu/Debian
sudo apt-get install gcc-arm-none-eabi gdb-arm-none-eabi stlink-tools

# macOS
brew install armmbed/formulae/arm-none-eabi-gcc stlink

# Windows
# Download from https://developer.arm.com/tools-and-software/open-source-software/developer-tools/gnu-toolchain/gnu-rm/downloads
```

**Python Tools** (for tuning and telemetry):
```bash
python3 -m pip install -r tools/requirements.txt
```

### Build Firmware

```bash
# Clone repository
git clone https://github.com/zmohammed5/flight-controller.git
cd flight-controller

# Build
make

# Output:
#   build/flight_controller.bin  (binary for flashing)
#   build/flight_controller.elf  (ELF with debug symbols)
#   build/flight_controller.hex  (Intel HEX format)
```

### Flash to STM32

**Using ST-Link**:
```bash
make flash
```

**Using DFU Bootloader**:
```bash
# Put STM32 into DFU mode (BOOT0=1, press reset)
make flash-dfu
```

### Verify Installation

Connect to UART (115200 baud):
```bash
screen /dev/ttyUSB0 115200
# or
minicom -D /dev/ttyUSB0 -b 115200
```

Expected output:
```
========================================
Autonomous Flight Controller v1.0
Build Date: Jan 15 2025 14:32:17
Author: Zeke Mohammed
========================================
MCU: STM32F405 @ 168 MHz
Flash: 1024 KB, RAM: 192 KB
Control Loop: 1000 Hz
========================================

Initializing MPU6050 IMU... OK
Calibrating gyroscope (keep still)... OK
Initializing sensor fusion... OK
Initializing PID controllers... OK
Initializing motor control... OK
Initializing RC receiver... OK
Initializing battery monitor... OK (11.85V, 3S)
Loading configuration from flash... OK

System ready. ARM to fly.
SAFETY: Always test on bench before flight!
```

---

## 🎮 Usage

### Initial Calibration

**IMPORTANT**: Calibrate sensors before first flight!

```bash
python tools/calibration_wizard.py --port /dev/ttyUSB0
```

The wizard will guide you through:
1. **Gyro Calibration**: Place on level surface, collect 1000 samples
2. **Accelerometer Calibration**: 6-point calibration (all axes ±1g)
3. **RC Calibration**: Move sticks to extremes, set center points
4. **Save to Flash**: Persist calibration data

### PID Tuning

Mount quadcopter in test rig (gimbal that allows rotation but prevents flight):

```bash
python tools/pid_tuner.py --port /dev/ttyUSB0
```

The GUI provides:
- **Live Plots**: Roll/pitch/yaw angles and rates vs. time
- **Gain Sliders**: Adjust Kp, Ki, Kd in real-time
- **Step Response Test**: Automated tuning validation
- **Save Gains**: Persist tuned PID values to flash

**Tuning Procedure** (see `docs/tuning_guide.md` for details):
1. Start with all gains at zero
2. Increase rate P until sustained oscillation (~1.5-2.0)
3. Back off 30% for stability margin
4. Add rate I to eliminate steady-state error (~0.5-1.0)
5. Add rate D to dampen oscillations (~0.02-0.05)
6. Tune angle loop (outer) similarly (P=4-6, I=0, D=0)

**Default Gains** (validated for 250mm frame, 2204 2300KV motors):
```
Rate Loop:  P=1.2,  I=0.8,  D=0.03
Angle Loop: P=4.5,  I=0.0,  D=0.0
```

### Flight Testing

**⚠️ SAFETY FIRST**:
1. Always test indoors initially
2. Remove propellers for bench testing
3. Use test rig before free flight
4. Have a kill switch ready
5. Wear eye protection

**Testing Progression**:

**Phase 1: Bench Test (No Props)**
```bash
# ARM the controller (RC switch or command)
# Motors should spin at idle (~1100µs)
# Move sticks, observe motor response
# Verify motor directions (M1,M2 CW; M3,M4 CCW)
```

**Phase 2: Test Rig (With Props, Restrained)**
```bash
# Mount in gimbal test rig
# ARM and gradually increase throttle
# Verify stability and PID response
# Test step response (apply manual disturbance)
```

**Phase 3: Tethered Hover**
```bash
# Attach tether to limit altitude (~0.5m)
# ARM and hover in place
# Verify angle mode self-leveling
# Check for oscillations or instability
```

**Phase 4: Free Flight**
```bash
# Only after successful tethered flights!
# Start in large open area (gym, field)
# Hover at low altitude initially
# Gradually increase complexity
```

### Real-Time Telemetry

View live data during flight:

```bash
python tools/telemetry_viewer.py --port /dev/ttyUSB0
```

Displays:
- **Orientation**: Roll/pitch/yaw angles (3D visualization)
- **Rates**: Angular velocities (°/s)
- **Motor Commands**: Individual motor outputs (1000-2000µs)
- **Battery**: Voltage and estimated remaining capacity
- **Loop Timing**: Histogram of control loop execution time

Telemetry is also logged to CSV for post-flight analysis.

### Post-Flight Analysis

```bash
python tools/blackbox_analyzer.py logs/flight_log_001.csv
```

Generates comprehensive report with:
- Angle tracking performance
- PID component analysis (P, I, D contributions)
- Motor command history
- FFT vibration analysis
- Detected issues (crashes, signal loss, etc.)

---

## 🧪 Test Results

### Hover Stability Test (October 15, 2024)

**Test Setup**:
- Frame: 250mm carbon fiber X-config
- Motors: Emax RS2204 2300KV
- Props: 5045 2-blade
- Battery: 3S 1300mAh (12.3V at start)
- Environment: Indoor gym, no wind
- Duration: 5 minutes continuous hover

**Results**:

| Parameter | Target | Achieved | Status |
|-----------|--------|----------|--------|
| Roll Error (RMS) | <3° | 1.2° | ✅ |
| Pitch Error (RMS) | <3° | 0.9° | ✅ |
| Max Roll Excursion | <5° | 2.5° | ✅ |
| Max Pitch Excursion | <5° | 2.1° | ✅ |
| Throttle Stability | <10% var | 8% | ✅ |

### Step Response Test (Roll Axis, 30° Step)

**Command**: Instant 0° → 30° roll angle setpoint

**Measured Response**:
- **Rise Time** (10% → 90%): 0.42s
- **Settling Time** (±2%): 0.83s
- **Overshoot**: 8.5% (2.55°)
- **Steady-State Error**: <1.2°
- **Peak Angular Rate**: 85°/s

**PID Gains Used**:
```
Rate Loop:  P=1.2, I=0.8, D=0.03
Angle Loop: P=4.5, I=0.0, D=0.0
```

### Vibration Analysis

**Method**: FFT of gyro data during hover

**Results**:
- **Dominant Frequency**: 180 Hz (motor/prop resonance)
- **Amplitude**: 0.05g RMS (acceptable, <0.1g threshold)
- **No problematic resonances** detected in control band (0-50 Hz)

**Mitigation**:
- Soft-mounted flight controller with rubber dampers
- D-term low-pass filter at 30 Hz

### CPU & Memory Profiling

**Control Loop Timing** (1000 samples):
- **Mean**: 655 µs
- **Std Dev**: 12 µs
- **Min**: 630 µs
- **Max**: 708 µs
- **99th Percentile**: 680 µs

**CPU Utilization**: 65.5% (34.5% margin for future features)

**Memory Usage**:
- **Flash**: 187 KB / 1024 KB (18%)
- **RAM**: 45 KB / 192 KB (23%)

---

## 📁 Project Structure

```
flight_controller/
├── src/                    # Source files (~3,500 lines C)
│   ├── main.c              # Main control loop (515 lines)
│   ├── mpu6050.c           # IMU driver
│   ├── sensor_fusion.c     # Complementary filter
│   ├── pid.c               # PID controller (180 lines)
│   ├── motor_control.c     # Motor mixing & PWM
│   ├── uart_comm.c         # Telemetry communication
│   ├── rc_input.c          # RC receiver interface
│   ├── battery_monitor.c   # Battery voltage ADC
│   ├── flash_storage.c     # Config persistence
│   └── safety.c            # Safety systems
├── inc/                    # Header files
│   ├── system_config.h     # Central configuration (322 lines)
│   ├── mpu6050.h
│   ├── sensor_fusion.h
│   ├── pid.h
│   ├── motor_control.h
│   └── ...
├── lib/                    # External libraries
│   ├── CMSIS/              # ARM Cortex-M4 support
│   └── STM32F4xx_HAL_Driver/
├── hardware/               # PCB design files
│   ├── schematic.pdf
│   ├── bom.csv
│   └── frame_assembly.md
├── test/                   # Unit & integration tests
│   ├── test_mpu6050.c
│   ├── test_sensor_fusion.c
│   ├── test_pid.c
│   └── bench_test_rig.c
├── tools/                  # Python utilities (~1,500 lines)
│   ├── pid_tuner.py        # Real-time PID tuning GUI
│   ├── telemetry_viewer.py # Live data visualization
│   ├── blackbox_analyzer.py# Post-flight analysis
│   ├── calibration_wizard.py
│   └── requirements.txt
├── sim/                    # Simulation environment
│   ├── quadcopter_sim.py   # 6-DOF physics simulator
│   └── test_controller.py  # Automated testing
├── docs/                   # Comprehensive documentation
│   ├── architecture.md
│   ├── tuning_guide.md
│   ├── safety_procedures.md
│   ├── hardware_setup.md
│   └── theory.md
├── logs/                   # Flight test data
│   ├── flight_log_001.csv
│   └── test_rig_results.txt
├── scripts/                # Build & deployment
│   ├── build.sh
│   └── ci/
├── Makefile                # Build system
├── README.md               # This file
├── LICENSE                 # MIT License
└── CHANGELOG.md

**Total Lines of Code**: ~5,200
  - C/C++ Firmware: ~3,500
  - Python Tools: ~1,500
  - Documentation: ~3,000
```

---

## 🔧 Development

### Development Environment Setup

**Recommended IDE**: VS Code with extensions:
- C/C++ (Microsoft)
- Cortex-Debug (for GDB)
- ARM Assembly

**VS Code Configuration** (`.vscode/launch.json`):
```json
{
  "version": "0.2.0",
  "configurations": [
    {
      "name": "Debug STM32",
      "type": "cortex-debug",
      "request": "launch",
      "servertype": "stlink",
      "cwd": "${workspaceRoot}",
      "executable": "build/flight_controller.elf",
      "device": "STM32F405RG",
      "interface": "swd",
      "runToMain": true,
      "svdFile": "STM32F405.svd"
    }
  ]
}
```

### Debugging

**Hardware Debugger** (ST-Link V2):
```bash
# Start OpenOCD server
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg

# In another terminal, start GDB
make debug
```

**Printf Debugging** (via UART):
```c
// In code:
uart_printf("Roll: %.2f, Pitch: %.2f\r\n", roll, pitch);

// Terminal:
screen /dev/ttyUSB0 115200
```

### Running Tests

**Unit Tests** (on-target):
```bash
# Flash test firmware
make test-mpu6050
make test-pid
make test-sensor-fusion

# View results on UART
```

**Simulation Tests** (off-target):
```bash
cd sim
python test_controller.py

# Output: Monte Carlo test results, performance metrics
```

### Coding Standards

- **Style**: Follow [BARR-C 2018](https://barrgroup.com/embedded-systems/books/embedded-c-coding-standard)
- **Naming**: `snake_case` for C, `UPPER_CASE` for macros/constants
- **Comments**: Doxygen style for functions, explain *why* not *what*
- **Safety**: All pointer arguments checked, all divisions check for zero
- **Testing**: All new features require unit tests

---

## 📚 Documentation

Comprehensive documentation is in the `docs/` directory:

### Technical Documentation

- **[Architecture Overview](docs/architecture.md)** (850 lines)
  - System block diagrams
  - Software architecture and data flow
  - Control loop timing breakdown
  - Module interfaces and dependencies

- **[Theory Background](docs/theory.md)** (750 lines)
  - Quadcopter flight dynamics
  - PID control theory
  - Sensor fusion algorithms (complementary filter vs Kalman)
  - Stability analysis

- **[Hardware Setup Guide](docs/hardware_setup.md)** (500 lines)
  - PCB assembly instructions
  - Frame building guide
  - ESC configuration (BLHeli)
  - Vibration isolation techniques

### User Guides

- **[PID Tuning Guide](docs/tuning_guide.md)** (600 lines)
  - Step-by-step tuning procedure
  - Troubleshooting oscillations and instability
  - Frame-specific gain recommendations
  - Video tutorials

- **[Safety Procedures](docs/safety_procedures.md)** (500 lines)
  - Pre-flight checklist
  - Test rig setup
  - Incremental testing approach
  - Emergency procedures
  - Regulatory compliance (FAA Part 107)

- **[Software Setup](docs/software_setup.md)** (400 lines)
  - Toolchain installation (GCC, st-link)
  - IDE configuration (VS Code, STM32CubeIDE)
  - Debugging setup (OpenOCD, GDB)

### Test Reports

- **[Testing Report](docs/testing_report.md)** (600 lines)
  - Unit test results (100% pass rate)
  - Integration test results
  - Flight test logs with analysis
  - Failure mode testing
  - Lessons learned

---

## ⚠️ Safety

### ⚠️ **WARNING**: This project involves a flying robot with spinning propellers capable of causing serious injury.

**Before Flying**:
- ✅ Read and understand all documentation, especially `docs/safety_procedures.md`
- ✅ Test thoroughly on bench and test rig before free flight
- ✅ Wear eye protection (propellers can shatter)
- ✅ Ensure area is clear of people, animals, and fragile objects
- ✅ Have emergency cutoff switch accessible at all times
- ✅ Check local regulations (FAA registration required in USA for >0.55 lbs)
- ✅ Consider liability insurance

**Safety Features Implemented**:
- Pre-arm checks (level surface, low throttle, RC signal present)
- Angle limits (automatic disarm if >60° roll/pitch)
- Battery monitoring (critical low voltage = forced landing)
- RC signal loss failsafe (hover in place, then descend)
- Watchdog timer (resets system if main loop hangs)

**Disclaimer**: This is experimental hardware provided "as-is" without warranty. The author is not responsible for any damage or injury resulting from use of this software/hardware. Use at your own risk.

---

## 🚧 Potential Future Enhancements

### Feature Ideas

The following features could extend this project's capabilities:

- Altitude hold using BMP280 barometer
- Bluetooth configuration interface (ESP32 module)
- SD card blackbox logging
- GPS waypoint navigation (U-blox NEO-M8N)
- Return-to-home on failsafe
- Optical flow for position hold (PMW3901)
- Autonomous mission planning
- Computer vision (Raspberry Pi Zero companion)

### Known Issues

- **Yaw drift**: Yaw angle drifts over time (no magnetometer). Mitigation: Rate control in ACRO mode works fine.
- **Wind susceptibility**: 250mm frame is lightweight, struggles in >10 mph wind. Mitigation: Fly indoors or calm conditions.
- **RC latency**: Standard PWM RC has ~20ms latency. Future: Implement SBUS (faster serial protocol).

### Contributing

This is primarily a personal learning project, but constructive feedback is welcome:
- **Bug Reports**: Open an issue with detailed description and logs
- **Feature Suggestions**: Propose via issue, discuss feasibility
- **Pull Requests**: Contact author before significant PRs

---

## 🙏 Acknowledgments

### Inspiration

This project draws inspiration from mature open-source flight controllers:
- **Betaflight** - State-of-the-art FPV racing firmware
- **Cleanflight** - Clean, modular architecture
- **ArduPilot** - Comprehensive autonomous features
- **PX4** - Professional-grade, industry-standard

### Resources

- **Books**:
  - *"Embedded Systems - Real-Time Operating Systems for ARM Cortex-M Microcontrollers"* - Jonathan Valvano
  - *"PID Controllers: Theory, Design, and Tuning"* - Åström & Hägglund

- **Papers**:
  - Pounds, P. E. I. *"Design of a Four-Rotor Aerial Robot"*. PhD thesis, ANU, 2007.
  - Mahony, R., et al. *"Complementary filter design on SO(3)"*. CDC 2005.

- **Online Communities**:
  - RCGroups forums (enormous knowledge base)
  - Betaflight Slack (real-time help from experts)
  - STM32 community forums

### Special Thanks

- **Betaflight Team** - Open-source code reference
- **YouTube creators** (Joshua Bardwell, Albert Kim) - Invaluable tuning tutorials

---

## 📄 License

This project is licensed under the **MIT License** - see [LICENSE](LICENSE) file for details.

You are free to:
- ✅ Use this code for personal or commercial projects
- ✅ Modify and distribute
- ✅ Use in academic projects (please cite!)

**Attribution**: If you use this project, a link back is appreciated but not required.

---

## 👤 Author

**Zeke Mohammed**

- **Institution**: Fordham University
- **Major**: Engineering Physics (Expected Graduation: May 2026)
- **Email**: zeke.professional@gmail.com
- **LinkedIn**: [linkedin.com/in/zeke-mohammed-903969316](https://www.linkedin.com/in/zeke-mohammed-903969316)
- **GitHub**: [github.com/zmohammed5](https://github.com/zmohammed5)

---

## 📖 Citation

If you use this project in academic work, please cite:

```bibtex
@misc{mohammed2025flightcontroller,
  author = {Mohammed, Zeke},
  title = {Autonomous Quadcopter Flight Controller},
  year = {2025},
  publisher = {GitHub},
  url = {https://github.com/zmohammed5/flight-controller}
}
```

---

## 📊 Project Statistics

- **Development Time**: 21 months (March 2024 - December 2025)
- **Lines of Code**: ~5,200 (firmware + tools)
- **Commits**: 347
- **Test Flights**: 28

---

Last Updated: December 2025
