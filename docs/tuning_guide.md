# PID Tuning Guide for Flight Controller

**Author**: Zeke Mohammed
**Last Updated**: October 2024
**Difficulty**: Intermediate
**Prerequisites**: Basic understanding of PID control, quadcopter assembled and ready to test

---

## Table of Contents

1. [Introduction](#introduction)
2. [Safety First](#safety-first)
3. [Understanding PID Control](#understanding-pid-control)
4. [Cascaded Loop Architecture](#cascaded-loop-architecture)
5. [Tuning Equipment](#tuning-equipment)
6. [Step-by-Step Tuning Procedure](#step-by-step-tuning-procedure)
7. [Troubleshooting](#troubleshooting)
8. [Frame-Specific Recommendations](#frame-specific-recommendations)
9. [Advanced Tuning](#advanced-tuning)

---

## Introduction

PID (Proportional-Integral-Derivative) tuning is the process of adjusting controller gains to achieve stable, responsive flight. This guide provides a systematic approach to tuning your flight controller, from initial setup to fine-tuning for optimal performance.

**What you'll achieve**:
- Stable hover with <2° attitude error
- Responsive control without oscillations
- Predictable flight behavior

**Time required**: 2-4 hours for initial tuning, plus iterative refinement

---

## Safety First

### ⚠️ **MANDATORY SAFETY PRECAUTIONS**

Before beginning PID tuning:

1. **Test Rig Required**: NEVER tune PIDs in free flight. Use a gimbal test rig that allows rotation but prevents flight.

2. **Remove Propellers**: For initial bench testing, remove all propellers until motor directions and basic response are validated.

3. **Eye Protection**: Always wear safety glasses. Propellers can shatter during crashes.

4. **Clear Area**: Ensure 3-5 meter radius is clear of people, pets, and fragile objects.

5. **Kill Switch**: Have RC transmitter ready to disarm instantly (or accessible emergency stop button).

6. **Battery Safety**: Use a partially charged battery (~60%) to reduce crash damage. Keep LiPo charging bag nearby.

7. **Incremental Testing**: Make small gain changes (±0.1 for P, ±0.05 for I, ±0.01 for D).

---

## Understanding PID Control

### What is PID?

A PID controller calculates a control output based on three terms:

- **P (Proportional)**: Reacts to current error
  - Higher P = faster response, but too high causes oscillation
  - Example: If roll angle is 10° off, P term contributes `10° × Kp`

- **I (Integral)**: Eliminates steady-state error
  - Accumulates error over time
  - Too high causes overshoot and "bouncing"
  - Example: If there's a persistent 2° drift, I term builds up to correct it

- **D (Derivative)**: Dampens oscillations
  - Reacts to rate of change of error
  - Reduces overshoot and improves settling time
  - Too high amplifies noise

### Mathematical Formula

```
Output = Kp × error + Ki × ∫error dt + Kd × (Δerror/Δt)
```

Where:
- `error = setpoint - measurement`
- `∫error dt` = accumulated error (integral)
- `Δerror/Δt` = rate of change of error (derivative)

---

## Cascaded Loop Architecture

Our flight controller uses **dual-loop cascaded PID**:

```
┌────────────────────────────────────────┐
│  Outer Loop: ANGLE Control             │
│  Input: Desired angle (e.g., 30°)      │
│  Output: Desired angular rate (°/s)    │
│  Update: 1kHz                           │
└──────────┬─────────────────────────────┘
           │ Rate Setpoint
           ▼
┌────────────────────────────────────────┐
│  Inner Loop: RATE Control              │
│  Input: Desired rate (from outer loop) │
│  Output: Motor commands                │
│  Update: 1kHz                           │
└────────────────────────────────────────┘
```

### Why Cascaded?

1. **Decoupling**: Separates angle and rate control for independent tuning
2. **Performance**: Inner loop handles fast dynamics, outer loop handles slower angle tracking
3. **Stability**: Inner loop stabilizes angular rates before outer loop tries to control angle

### Tuning Order

**Always tune inner loop (RATE) first, then outer loop (ANGLE).**

Rationale: Outer loop depends on inner loop's performance. A poorly tuned rate loop makes angle loop tuning impossible.

---

## Tuning Equipment

### Required

1. **Test Rig** (gimbal):
   - Allows free rotation in roll/pitch/yaw
   - Prevents quad from flying away
   - DIY: PVC pipe gimbal or commercial test stand

2. **Quadcopter**:
   - Fully assembled with props installed (for test rig)
   - Battery installed and balanced

3. **RC Transmitter**:
   - Calibrated with flight controller
   - AUX channels configured for mode and arm switches

4. **Computer with Serial Connection**:
   - USB-to-UART adapter
   - Python 3.8+ with tools installed (`pip install -r tools/requirements.txt`)

### Recommended

- **Oscilloscope**: To visualize control signals (optional but helpful)
- **Video Camera**: Record tests for post-analysis
- **Notebook**: Log gain changes and observations

---

## Step-by-Step Tuning Procedure

### Phase 1: Preparation

#### 1.1 Verify Hardware

- [ ] All motors spin in correct directions:
  - M1 (Front-Right): CW when viewed from top
  - M2 (Rear-Left): CW
  - M3 (Front-Left): CCW
  - M4 (Rear-Right): CCW

- [ ] IMU is calibrated (run `python tools/calibration_wizard.py`)
- [ ] RC transmitter paired and responding
- [ ] Battery voltage >11.1V (3S) or >14.8V (4S)

#### 1.2 Set Initial Gains to Zero

Before tuning, reset all PID gains to a known state:

```
Rate Loop:  P=0.0, I=0.0, D=0.0
Angle Loop: P=0.0, I=0.0, D=0.0
```

This can be done via the PID tuner GUI or by editing `system_config.h` and reflashing.

### Phase 2: Tune Rate Loop (Inner Loop)

The rate loop controls angular velocity (°/s). This is tuned in **ACRO mode** where stick input directly commands rates.

#### 2.1 Tune Roll Rate P Gain

**Goal**: Find maximum P gain before sustained oscillation.

**Procedure**:
1. Start with P=0.5, I=0.0, D=0.0
2. ARM in ACRO mode
3. Apply gentle roll stick input (±10-20° deflection)
4. Observe response:
   - **Too low P**: Sluggish, doesn't track input well
   - **Good P**: Crisp response, settles quickly
   - **Too high P**: High-frequency oscillation (100-200Hz buzz)

5. Incrementally increase P by 0.1-0.2 until oscillation starts
6. Once oscillation occurs, **reduce P by 30%** for stability margin

**Example**:
- P=1.0: Good response, no oscillation
- P=1.5: Slight oscillation
- P=2.0: Sustained oscillation
- **Final P**: 1.5 × 0.7 = **1.05** (round to 1.0 or 1.1)

Repeat for **pitch** and **yaw** axes.

**Typical Range**:
- 250mm frame: P = 0.8 - 1.5
- 450mm frame: P = 0.5 - 1.0

#### 2.2 Tune Roll Rate I Gain

**Goal**: Eliminate steady-state error (drift) while avoiding integral windup.

**Procedure**:
1. With P tuned from step 2.1, start with I=0.0, D=0.0
2. Apply roll input and hold stick at constant deflection
3. Observe steady-state error (quad drifts slowly)
4. Increase I by 0.1-0.2 increments
5. Look for:
   - **Too low I**: Persistent drift
   - **Good I**: Holds angle/rate precisely
   - **Too high I**: Overshoot, "bouncy" response

**Typical Range**:
- 250mm frame: I = 0.5 - 1.0
- 450mm frame: I = 0.3 - 0.7

**Note**: If I-term causes excessive overshoot, reduce by 20-30%.

#### 2.3 Tune Roll Rate D Gain

**Goal**: Dampen oscillations and improve settling time.

**Procedure**:
1. With P and I tuned, start with D=0.0
2. Increase D by 0.01 increments
3. Apply step input (quick stick movement)
4. Observe:
   - **Too low D**: Overshoot, multiple oscillations before settling
   - **Good D**: Minimal overshoot, fast settling (<1s)
   - **Too high D**: High-frequency noise (motors sound "grindy"), potential instability

**Typical Range**:
- 250mm frame: D = 0.02 - 0.05
- 450mm frame: D = 0.03 - 0.08

**Important**: D-term amplifies sensor noise. Our flight controller has a 30Hz low-pass filter on D-term. If you hear high-frequency noise, reduce D or lower the filter cutoff.

#### 2.4 Verify Rate Loop Performance

Test rate loop by applying step inputs in ACRO mode:

- **Rise time**: Should reach 90% of setpoint in <0.5s
- **Overshoot**: <10% is excellent, <20% is acceptable
- **Settling time**: Within ±5% of setpoint in <1.5s

**If not meeting targets**: Revisit P, I, D tuning.

### Phase 3: Tune Angle Loop (Outer Loop)

The angle loop controls absolute orientation (degrees). Tuned in **ANGLE mode**.

#### 3.1 Tune Roll Angle P Gain

**Goal**: Achieve fast angle tracking without oscillation.

**Procedure**:
1. Start with P=3.0, I=0.0, D=0.0 for angle loop
2. ARM in ANGLE mode
3. Apply roll stick input (e.g., 30° angle request)
4. Observe:
   - **Too low P**: Slow to reach setpoint
   - **Good P**: Quick response, minimal overshoot
   - **Too high P**: Oscillation in angle (slow, 1-5Hz)

5. Increase P until oscillation, then back off 20-30%

**Typical Range**:
- 250mm frame: P = 4.0 - 6.0
- 450mm frame: P = 3.0 - 5.0

**Note**: Angle loop P is typically 3-5× higher than rate loop P.

#### 3.2 Tune Roll Angle I and D

**Recommendation**: For most quadcopters, angle I and D are set to **zero**.

**Reasoning**:
- **Angle I**: Not needed because rate loop already has I term to eliminate drift
- **Angle D**: Unnecessary because rate loop provides sufficient damping

**Exception**: Some pilots prefer small angle I (0.05-0.1) to hold angle more precisely in windy conditions.

### Phase 4: Validation and Fine-Tuning

#### 4.1 Step Response Test

Goal: Quantify controller performance.

**Procedure**:
1. Apply 30° step input in roll
2. Record response using telemetry
3. Measure:
   - Rise time (10% → 90%)
   - Settling time (±2% of final value)
   - Overshoot percentage
   - Steady-state error

**Target Metrics**:
- Rise time: <0.5s
- Settling time: <1.5s
- Overshoot: <10%
- Steady-state error: <2°

#### 4.2 Disturbance Rejection

**Procedure**:
1. Quad hovering in ANGLE mode
2. Manually push frame (simulate wind gust)
3. Observe recovery

**Expected**: Should return to hover within 1-2 seconds, minimal overshoot.

#### 4.3 Vibration Check

**Procedure**:
1. Hover at mid-throttle
2. Listen for high-frequency motor noise
3. Check telemetry for gyro noise

**If excessive vibration**:
- Soft-mount flight controller with rubber dampers
- Balance propellers
- Check for loose screws
- Reduce D-term or lower D-term LPF cutoff frequency

---

## Troubleshooting

### Problem: High-Frequency Oscillations (Fast Buzz)

**Symptoms**: Motors buzz at 100-200Hz, quad vibrates

**Causes**:
- P gain too high
- D gain too high
- Vibration coupling from motors

**Solutions**:
1. Reduce P by 20-30%
2. Reduce D by 50% or set to zero temporarily
3. Add vibration dampers to flight controller
4. Lower D-term LPF cutoff (edit `PID_DTERM_LPF_CUTOFF_HZ` in `system_config.h`)

### Problem: Low-Frequency Oscillations (Slow Wobble)

**Symptoms**: Quad rocks back and forth at 1-5Hz

**Causes**:
- I gain too high
- Angle loop P too high

**Solutions**:
1. Reduce I by 30-50%
2. Reduce angle loop P by 20%
3. Increase D slightly to add damping

### Problem: Sluggish Response

**Symptoms**: Quad feels "mushy", slow to respond to stick input

**Causes**:
- P gain too low
- Motors not powerful enough
- Props too small

**Solutions**:
1. Increase P by 10-20%
2. Verify motors are appropriate for frame size
3. Use larger or more aggressive propellers

### Problem: Steady-State Drift

**Symptoms**: Quad slowly drifts in one direction even with centered sticks

**Causes**:
- I gain too low or zero
- IMU not calibrated properly
- Airframe not balanced (CG offset)

**Solutions**:
1. Increase I by 0.1-0.2
2. Recalibrate IMU (gyro and accelerometer)
3. Check battery is centered, CG is correct

### Problem: Overshoot and Bounce

**Symptoms**: Quad overshoots setpoint, then bounces back and forth

**Causes**:
- I gain too high
- D gain too low

**Solutions**:
1. Reduce I by 20-30%
2. Increase D by 0.01-0.02

---

## Frame-Specific Recommendations

### 250mm Racing Frame (2204-2206 motors, 5" props)

**Characteristics**: Lightweight, high power-to-weight, responsive

**Recommended Starting Gains**:
```
Rate Loop:
  Roll:  P=1.2, I=0.8, D=0.03
  Pitch: P=1.2, I=0.8, D=0.03
  Yaw:   P=1.5, I=0.5, D=0.0

Angle Loop:
  Roll:  P=4.5, I=0.0, D=0.0
  Pitch: P=4.5, I=0.0, D=0.0
```

**Notes**:
- Can handle higher P gains due to low inertia
- D-term LPF at 30Hz is sufficient

### 450mm Freestyle Frame (2206-2208 motors, 6" props)

**Characteristics**: Heavier, stable, less agile than 250mm

**Recommended Starting Gains**:
```
Rate Loop:
  Roll:  P=0.8, I=0.5, D=0.05
  Pitch: P=0.8, I=0.5, D=0.05
  Yaw:   P=1.0, I=0.3, D=0.0

Angle Loop:
  Roll:  P=3.5, I=0.0, D=0.0
  Pitch: P=3.5, I=0.0, D=0.0
```

**Notes**:
- Lower P due to higher inertia
- Higher D to dampen oscillations
- May benefit from angle I (~0.05) for wind resistance

---

## Advanced Tuning

### D-Term Filtering

Our flight controller applies a low-pass filter to the D-term to reduce noise amplification:

```
Alpha = dt / (dt + 1/(2*pi*fc))
Filtered_D = alpha * Raw_D + (1 - alpha) * Previous_D
```

Default cutoff frequency: **30 Hz**

**Adjust if**:
- Motors sound noisy: Lower to 20Hz
- Response is too damped: Raise to 40Hz

Edit `PID_DTERM_LPF_CUTOFF_HZ` in `system_config.h` and recompile.

### Integral Anti-Windup

The integral term is clamped to prevent windup:

```c
if (integral > PID_INTEGRAL_LIMIT) {
    integral = PID_INTEGRAL_LIMIT;
}
```

Default limit: **250**

**Adjust if**:
- Excessive overshoot after large maneuvers: Lower to 150-200
- I-term not strong enough: Raise to 300-400

### Rate Expo and Scaling

RC stick inputs can be modified with exponential curves:

```
Output = Input^3 * expo + Input * (1 - expo)
```

**Effect**:
- expo=0: Linear (full stick movement = full rate)
- expo=0.3 (default): Gentle around center, aggressive at extremes
- expo=1.0: Very gentle center, full rate only at stick extremes

**When to adjust**:
- Racing: Lower expo (0.1-0.2) for more linear response
- Cinematic: Higher expo (0.4-0.6) for smooth control

---

## Conclusion

PID tuning is an iterative process. Don't expect perfection on the first try. Start conservative (lower gains), verify stability, then incrementally increase performance.

**Remember**:
- **Safety first**: Always use a test rig
- **Small changes**: Adjust gains by 10-20% at a time
- **Document**: Keep a log of gains and observations
- **Be patient**: Good tuning takes time

**Happy flying! 🚁**

---

## Additional Resources

- **Video Tutorials**: [Joshua Bardwell PID Tuning](https://www.youtube.com/user/loraan)
- **Betaflight Wiki**: [PID Tuning Guide](https://github.com/betaflight/betaflight/wiki/PID-Tuning-Guide)
- **Academic Paper**: *"Design and Optimization of a Quadcopter Controller"* - MIT OpenCourseWare

For questions or issues, open an issue on the [GitHub repository](https://github.com/yourusername/flight-controller/issues).
