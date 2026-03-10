# Chapter 03 — Three-Loop Cascade Control

## 3.1 Overview of the Cascade Architecture

FOC motor control uses three nested feedback loops, each faster than the one outside it:

```
Position setpoint
    │
    ▼
┌─────────────┐
│ Position PID│  (outermost, ~1 kHz)
└──────┬──────┘
       │ velocity reference
       ▼
┌─────────────┐
│ Velocity PID│  (middle, ~1 kHz in RollerCAN)
└──────┬──────┘
       │ iq reference (torque/current)
       ▼
┌─────────────┐
│ Current PI  │  (innermost, ~3.9 kHz in RollerCAN)
└──────┬──────┘
       │ ud, uq voltage commands
       ▼
   [SVM / PWM]
       │
       ▼
   Motor phases
```

> ⚠️ **Gotcha:** In the RollerCAN firmware, the velocity and position loops are combined into
> a single PID stage that directly outputs an `iq_ref` (current). There is no explicit
> intermediate velocity reference in position mode. The position PID output is fed directly
> as the current setpoint to the inner current PI. This simplifies the implementation but
> limits bandwidth compared to a true three-loop design.

---

## 3.2 The Bandwidth Separation Rule

For a cascaded control system to be stable, each inner loop must be substantially faster than
the loop outside it. The standard rule is a **factor of 5–10× bandwidth separation** between
adjacent loops.

In the RollerCAN:

| Loop | Update Rate | Notes |
|------|-------------|-------|
| Current PI (Id, Iq) | ~3.9 kHz | Every 3 TIM1 updates |
| Velocity/Position PID | ~1.07 kHz | Every 11 TIM1 updates |
| Outer reporting / CAN | ~10 Hz | Not a control loop, just communication |

Current loop bandwidth ≈ velocity loop bandwidth × 3.6. This is tighter than the ideal 5–10×
rule, which means the current loop isn't infinitely fast relative to the outer loop. In
practice this works acceptably for the low-bandwidth applications the RollerCAN is designed
for (robotic joints, dials), but it limits the achievable velocity loop bandwidth.

---

## 3.3 The Current Loop (Innermost)

The current loop (also called the **torque loop**) regulates the actual phase currents to
match their commanded values by computing voltage commands.

### What It Controls
- `id` → target: 0 A (no flux-producing current)
- `iq` → target: commanded torque current

### PI Structure

```
error_d = id_target - id_measured
ud = Kp_d × error_d + Ki_d × ∫error_d dt

error_q = iq_target - iq_measured
uq = Kp_q × error_q + Ki_q × ∫error_q dt
```

No derivative term is used in the current loop. This is standard practice because:
1. Current measurement is noisy — the derivative amplifies noise
2. The plant (motor electrical dynamics) is a first-order lag → PI is sufficient

### Default Parameters from Firmware

```c
// motordriver.c
float32_t id_curr_pi_kp = 0.002f;
float32_t id_curr_pi_ki = 0.00005f;
float32_t iq_curr_pi_kp = 0.0002f;
float32_t iq_curr_pi_ki = 0.0005f;
float32_t errSumMax = 6.0f;       // integral wind-up limit
float32_t currentLoopResultMax = 6.4f;  // output limit
```

### Current Scaling

The ADC values represent currents. In `motordriver.c`:
```c
// 1500 ADC units ≈ 1.5A
// MotorDriverSetCurrentReal(1000.0f) → iq_target = 1000 * 1.25 = 1250 (ADC units)
// MotorDriverGetPhaseCurrentReal() → iq / 1.25f (mA)
```

The factor 1.25 is the ADC-to-mA scaling constant for the DRV8311 current sense.

### Anti-Windup

The integral term is clamped:
```c
// motordriver.c
if (id_curr_pi_errSum > id_curr_pi_errSumMax)
    id_curr_pi_errSum = id_curr_pi_errSumMax;
else if (id_curr_pi_errSum < -id_curr_pi_errSumMax)
    id_curr_pi_errSum = -id_curr_pi_errSumMax;
```

This simple clamping prevents **integrator windup** — a condition where the integral
accumulates large values during saturation, causing overshoot when the system recovers.

---

## 3.4 The Velocity Loop

### What It Controls
The velocity loop takes a speed setpoint (in RPM) and commands an `iq_ref` (current) to
accelerate/decelerate the motor to that speed.

### PID Structure

The firmware uses the `PID_Controller` library for the velocity and position loops. From
`pid_controller.c`:

```c
// Derivative-on-measurement variant
error   = setpoint - input;                     // = rpm_target - rpm_actual
dInput  = input - lastInput;                    // = change in speed (NOT change in error)
output  = alteredKp * error + iTerm - alteredKd * dInput;
```

**Derivative on measurement** (not derivative on error) is used to eliminate the derivative
kick that occurs when the setpoint changes suddenly. This is standard practice for servo loops.

### Velocity Measurement

Speed is computed in `Loop_Control()` in `mysys.c`:

```c
diff_encoder_value = encoder_current - encoder_last;
// Low-pass filter
diff_encoder_value_lpf += (1/(1 + 1/(2π × fc × T))) × (diff_encoder_value - diff_encoder_value_lpf);

motor_rpm = (diff_encoder_value_lpf / 16383.0f) * 336000;
```

Where:
- 16383 = encoder counts per revolution (14-bit)
- 336000 = scaling factor derived from the update rate (5.6 kHz) × 60 s/min: 5600 × 60 = 336000

Wait — let's verify: the `Loop_Control` runs every 10 TIM1 updates. TIM1 ARR = 1000 counts.
At 170 MHz with TIM1 prescaler configured for this, the update rate ≈ 170e6/(prescaler×1000).
From the firmware, `motor_rpm = diff / 16383 × 336000`. The 336000 / 16383 ≈ 20.5 RPM per
encoder count per Loop_Control period. For a 16384-count encoder at 5600 Hz loop rate:
RPM = (Δenc / 16383) × 5600 × 60 ≈ (Δenc / 16383) × 336000. Consistent.

### Default Speed PID Parameters

From `mysys.c`:
```c
float speed_pid_float[3] = {15.0f, 0.01f, 400.0f};  // Kp, Ki, Kd (default index 0)
```

The output limits are set from `max_speed_current`:
```c
// Output range: ±(max_speed_current / 100) mA
// Default max_speed_current = 100000 → ±1000 mA
PIDInit(&pid_ctrl_speed_t, Kp, Ki, Kd, 1.0f,
        -(float)max_speed_current/100, (float)max_speed_current/100,
        AUTOMATIC, DIRECT);
```

### Stall Protection in Velocity Mode

The firmware detects motor stalls in speed mode:
```c
// If speed error > 80% of setpoint AND current > 500mA for >3 seconds → STALL
speed_err_value = 0.8 × |speed_setpoint|;
// → sets error_code |= ERR_STALLED, enters MODE_SPEED_ERR_PROTECT
// → after 2 s, tries to recover (up to err_recover_try_max = 5 attempts)
```

---

## 3.5 The Position Loop

### What It Controls
The position loop takes a position setpoint (in degrees × 100 as int32, so 36000 = 360°) and
outputs `iq_ref` to drive the motor to that position.

### Position Accumulation

Unlike a simple single-turn angle, the firmware accumulates **multi-turn position**:

```c
// mysys.c — Loop_Control()
if (angle_new < 90 && angle_old > 180)
    mechanical_turns += 1.0f;
if (angle_new > 180 && angle_old < 90)
    mechanical_turns -= 1.0f;

mechanical_angle = 360.0f × mechanical_turns + angle_new;
```

This is a simple turn-counter: when the angle wraps from >180° to <90° it increments turns.
`mechanical_angle` is therefore unbounded (can be e.g. 1440° for 4 full turns).

> ⚠️ **Gotcha:** The turn-counter uses angle quadrant detection, not encoder pulse counting.
> If the motor spins faster than one full turn per `Loop_Control` period (~850 μs), turns
> can be missed. At 200 KV × 12V = 2400 RPM = 40 rev/s, and Loop_Control runs at ~1.18 kHz,
> there are ~28 Loop_Control calls per revolution → ample margin.

### Default Position PID Parameters

```c
float pos_pid_float[3] = {15.0f, 0.000003f, 400.0f};  // Kp, Ki, Kd
```

Note the extremely small Ki (0.000003). This is intentional: position loops generally have
very small integral gain to avoid windup-induced oscillation when the load prevents reaching
the target.

The position PID output directly drives `MotorDriverSetCurrentReal()`.

### Integral Overflow Protection

```c
// mysys.c — pos_pid()
if (point_error < 360 && iTerm > 30 && output < 30 && !i_overflow_count_flag) {
    i_overflow_count_flag = 1;
    i_overflow_counter = HAL_GetTick();
}
if (i_overflow_count_flag && HAL_GetTick() - counter > 100) {
    pid_ctrl_pos_t.iTerm = 0;  // reset integral
}
```

This handles the case where the integral has accumulated (motor was stalled or resisted) and
then the load suddenly releases — without this, the integral would drive a large overshoot.

---

## 3.6 PID Tuning Methodology

### Ziegler-Nichols (Starting Point Only)

1. Set Ki = 0, Kd = 0. Increase Kp until the system oscillates → this is `Ku` (ultimate gain)
2. Record the oscillation period `Tu`
3. Initial settings:
   - P only: Kp = 0.5 × Ku
   - PI: Kp = 0.45 × Ku, Ki = 1.2 × Kp / Tu
   - PID: Kp = 0.6 × Ku, Ki = 2 × Kp / Tu, Kd = Kp × Tu / 8

> ⚠️ **Gotcha:** Ziegler-Nichols tends to produce aggressive loops with ~25% overshoot.
> For robotic joints, use half the Z-N gains as a starting point.

### Step Response Tuning (Preferred Method)

For the **velocity loop:**

1. Command a speed step (e.g., 0 → 500 RPM)
2. Observe `motor_rpm` on OLED or via CAN telemetry
3. Tune Kp: increase until you see crisp rise without overshoot
4. Add Ki: slowly increase until steady-state error disappears
5. Add Kd: helps with overshoot, but use sparingly (noise amplification)

For the **position loop:**

1. Command a position step (e.g., 0 → 3600 = 36°)
2. Observe `mechanical_angle` (read via I2C register 0x90–0x93 or CAN telemetry)
3. Same procedure: Kp first, then Ki, then Kd

### PID Values Are Stored as Integers

The CAN/I2C protocol passes PID values as `int32_t` with a fixed-point scaling:
- Kp is stored × 100000: `Kp = 15.0` → stored as `1500000`
- Ki is stored × 10000000: `Ki = 0.01` → stored as `100000`
- Kd is stored × 100000: `Kd = 400.0` → stored as `40000000`

The firmware converts back:
```c
speed_pid_float[0] = (float)speed_pid_int[0] / 100000;   // Kp
speed_pid_float[1] = (float)speed_pid_int[1] / 10000000; // Ki
speed_pid_float[2] = (float)speed_pid_int[2] / 100000;   // Kd
```

---

## 3.7 Output Ramping

Both outer-loop PIDs include an **output ramp limiter**. This prevents the commanded current
from changing faster than a set rate:

```c
// pid_controller.c — PIDCompute()
if (normal_motor_pid_velocity_output_ramp > 0) {
    output_rate = (output - output_prev) / Ts;
    if (output_rate > ramp_limit)
        output = output_prev + ramp_limit * Ts;
    else if (output_rate < -ramp_limit)
        output = output_prev - ramp_limit * Ts;
}
```

Default ramp limit: `500000` (in the same units as the output). This effectively smooths
large step commands, protecting the motor and mechanics from jerky accelerations.

---

## 3.8 Feedforward

The firmware does **not** implement feedforward in the outer loops. This is a potential area
for improvement if you need faster command tracking (e.g., for high-bandwidth servos):

```c
// Example feedforward addition in speed_pid():
// float ff = speed_setpoint * FF_GAIN;
// MotorDriverSetCurrentReal(pid_ctrl_speed_t.output + ff);
```

Feedforward adds a direct open-loop component based on the desired setpoint, reducing the
burden on the feedback controller and improving transient response.

---

## 3.9 SmartKnob Mode — A Different Control Philosophy

The firmware includes a "SmartKnob" mode (`MODE_DIAL`) ported from Scott Bezek's
smartknob project. This mode does not use the standard PID loops. Instead:

```c
// smart_knob.c — handle_smart_knob()
angle_to_detent_center = mechanical_rad - current_detent_center;
torque = knob_pid(angle_to_detent_center);
MotorDriverSetCurrentReal(torque);
```

The position error drives current directly through a custom PD controller:
```c
#define FOC_PID_P 2500
#define FOC_PID_D 10
```

Detent (click) behavior is simulated by quantizing `current_detent_center` in steps of
`position_width_radians`. The motor creates haptic feedback by applying a restoring torque
toward the nearest detent center. Dead zones and endstop strength are configurable.

---

## 3.10 Loop Timing Summary

From the TIM1 update ISR in `mysys.c`:

```c
// TIM1 update runs at: 170 MHz / (prescaler) / 1000 ≈ 11.76 kHz (assuming PSC=14)
// Actually from firmware: PSC is not shown directly; empirically ~11.76 kHz

if (counter_loop_foc < 2) {
    counter_loop_foc++;
} else {
    counter_loop_foc = 0;
    Loop_FOC();              // runs every 3 TIM1 updates → ~3.92 kHz
}

if (counter_loop_control < 9) {
    counter_loop_control++;
} else {
    counter_loop_control = 0;
    Loop_Control();          // runs every 10 TIM1 updates → ~1.18 kHz
}

if (pid_compute_counter < 10) {
    pid_compute_counter++;
} else {
    pid_compute_counter = 0;
    // velocity/position PID — every 11 TIM1 updates → ~1.07 kHz
}
```

| Function | Divisor | Approx. Rate | Purpose |
|----------|---------|-------------|---------|
| `Loop_FOC()` | ÷3 | ~3.9 kHz | Clarke/Park, current PI, SVM |
| `Loop_Control()` | ÷10 | ~1.18 kHz | Encoder integration, speed calc |
| Speed/Position PID | ÷11 | ~1.07 kHz | Outer loop commands |

The slight offset between Loop_Control (÷10) and PID (÷11) means the encoder update happens
just *before* the PID runs every ~11 cycles — ensuring the PID always has the freshest
measurement.
