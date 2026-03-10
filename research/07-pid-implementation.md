# Chapter 07 — PID Implementation in Embedded C

## 7.1 Library Overview

The RollerCAN uses a **modified version of Brett Beauregard's Arduino PID library**,
ported to C and extended by Trent Cleghorn. The original C++ Arduino library is famous for
its blog series "Improving the Beginner's PID" — each improvement adding robustness.

**License:** GPLv3 (Brett Beauregard / Trent Cleghorn)  
**Source file:** `MyFile/src/pid_controller.c`

The RollerCAN adds:
- Output ramp limiting (acceleration cap)
- Real-time sample period measurement via `micros()` (SysTick-based)

---

## 7.2 The PIDControl Structure

```c
// pid_controller.h
typedef struct {
    float dispKp, dispKi, dispKd;         // Display gains (user-facing, not altered)
    float alteredKp, alteredKi, alteredKd; // Actual gains (modified for direction)
    
    float input;       // current measurement (set by caller)
    float output;      // PID result (read by caller)
    float setpoint;    // desired value (set by caller)
    
    float iTerm;       // integral accumulator
    float lastInput;   // previous measurement (for D-on-measurement)
    float output_prev; // previous output (for ramp limiting)
    
    float outMin, outMax;           // output clamping
    float sampleTime;               // configured sample period (seconds)
    float my_Ts;                    // measured actual sample period
    uint32_t my_timestamp_now;      // micros() at start of last compute
    uint32_t my_timestamp_prev;     // micros() at start of previous compute
    
    float point_error;              // current error (for external monitoring)
    float normal_output_rate;       // current output slew rate
    float normal_motor_pid_velocity_output_ramp; // max slew rate
    
    PIDMode mode;                   // MANUAL or AUTOMATIC
    PIDDirection controllerDirection; // DIRECT or REVERSE
} PIDControl;
```

---

## 7.3 The Discrete PID Algorithm

### Standard Position-Form PID

The textbook discrete PID (position form) is:

```
u[k] = Kp × e[k] + Ki × Ts × Σe[k] + Kd/Ts × (e[k] - e[k-1])
```

where `e[k] = setpoint - measurement`, `Ts` = sample period.

### What the Library Actually Computes

```c
// pid_controller.c — PIDCompute()
error  = pid->setpoint - pid->input;

// Integral: accumulate error × Ki (Ki already has Ts baked in via PIDSampleTimeSet)
pid->iTerm += pid->alteredKi * error;
pid->iTerm = CONSTRAIN(pid->iTerm, pid->outMin, pid->outMax);

// Derivative on measurement (NOT on error)
dInput = pid->input - pid->lastInput;

// Output
pid->output = pid->alteredKp * error + pid->iTerm - pid->alteredKd * dInput;
pid->output = CONSTRAIN(pid->output, pid->outMin, pid->outMax);
```

**Key differences from textbook:**

1. **No Ts in the algorithm.** The library's `PIDTuningsSet()` stores `alteredKi = Ki` and
   `alteredKd = Kd` directly. The original Arduino library baked in `Ts` via:
   ```c
   alteredKi = Ki * Ts
   alteredKd = Kd / Ts
   ```
   The RollerCAN version **skips the Ts adjustment** — `alteredKi = Ki` and `alteredKd = Kd`.
   This means the Ki passed to `PIDTuningsSet` already incorporates the sample period
   (or you must account for it in your gains).

2. **Derivative on measurement.** Instead of `Kd × (e[k] - e[k-1])`, it uses
   `-Kd × (input[k] - input[k-1])`. These are mathematically equivalent *except* when the
   setpoint changes: derivative-on-measurement does not spike the output on setpoint steps.

3. **Integral clamped to output range.** The `iTerm` itself is constrained to `[outMin, outMax]`,
   providing effective anti-windup.

> ⚠️ **Gotcha:** Because `alteredKi = Ki` directly (no Ts scaling), if you change the PID
> compute rate (e.g., from 1.07 kHz to 500 Hz), the integral will accumulate at half the
> rate — but the code doesn't automatically compensate. You need to adjust Ki manually.

---

## 7.4 Real-Time Sample Period Measurement

```c
pid->my_timestamp_now  = micros();
pid->my_Ts = (pid->my_timestamp_now - pid->my_timestamp_prev) * 1e-6f;
// Sanity check: clamp to 1 ms if measured Ts is invalid
if (pid->my_Ts <= 0 || pid->my_Ts > 0.5f)
    pid->my_Ts = 1e-3f;
```

`micros()` is implemented in `mysys.c`:
```c
uint32_t micros(void) {
    return DWT->CYCCNT / (SystemCoreClock / 1000000);
}
```

The DWT (Data Watchpoint and Trace) unit's `CYCCNT` register counts CPU cycles since reset.
Dividing by clock-frequency-in-MHz gives microseconds. On STM32G431 at 170 MHz, this gives
~5.88 ns resolution.

> ⚠️ **Gotcha:** The `CYCCNT` register wraps around every 2^32 cycles = about 25.3 seconds
> at 170 MHz. The subtraction `now - prev` handles this correctly via unsigned 32-bit
> arithmetic wrapping, as long as consecutive calls are less than 25 seconds apart.

---

## 7.5 Output Ramp Limiting

```c
#define FOC_PID_OUTPUT_RAMP  500000   // units/second

if (pid->normal_motor_pid_velocity_output_ramp > 0) {
    pid->normal_output_rate = (pid->output - pid->output_prev) / pid->my_Ts;
    
    if (pid->normal_output_rate > pid->normal_motor_pid_velocity_output_ramp)
        pid->output = pid->output_prev + pid->normal_motor_pid_velocity_output_ramp * pid->my_Ts;
    else if (pid->normal_output_rate < -pid->normal_motor_pid_velocity_output_ramp)
        pid->output = pid->output_prev - pid->normal_motor_pid_velocity_output_ramp * pid->my_Ts;
}
```

With `FOC_PID_OUTPUT_RAMP = 500000` mA/s and the PID running at ~1.07 kHz (Ts ≈ 935 μs):

```
Maximum per-step change = 500000 × 0.000935 ≈ 467.5 mA per PID step
```

This limits acceleration to 467.5 mA per step, preventing abrupt current commands that could
cause mechanical shock or trigger OCP.

---

## 7.6 Anti-Windup Strategy

The library uses **integrator output clamping** (simple anti-windup):

```c
pid->iTerm = CONSTRAIN(pid->iTerm, pid->outMin, pid->outMax);
```

This limits the integrator to the same range as the output. When the output is saturated:
- The integrator is also saturated → it stops accumulating in the saturating direction
- As soon as the error reverses, the output responds immediately

**Alternative strategies (not used here):**
- Back-calculation: `iTerm -= Ki_b × (output_clipped - output_unclipped)`
- Conditional integration: freeze iTerm when output is saturated and error has same sign

For the RollerCAN's operating range (low-speed robotic joints, light loads), the simple
clamping approach works well.

---

## 7.7 Bumpless Transfer (MANUAL ↔ AUTOMATIC)

When switching from MANUAL mode (open-loop) to AUTOMATIC:

```c
if (pid->mode != mode && mode == AUTOMATIC) {
    pid->iTerm    = pid->output;       // pre-load iTerm with current output
    pid->lastInput = pid->input;       // initialize derivative memory
    pid->iTerm = CONSTRAIN(pid->iTerm, pid->outMin, pid->outMax);
}
```

Pre-loading `iTerm = output` ensures the first automatic output equals the last manual output
— no sudden jump ("bump"). This is the standard **bumpless transfer** technique.

---

## 7.8 Default PID Values and Their Meaning

From `mysys.c`:

```c
// Speed PID (index 0, default single set)
float speed_pid_float[3] = {15.0f, 0.01f, 400.0f};  // Kp, Ki, Kd

// Position PID
float pos_pid_float[3]   = {15.0f, 0.000003f, 400.0f};
```

The integer storage (for CAN/I2C transmission):
```c
// speed_pid_int = speed_pid_float × scale_factor
// Kp: 15.0 × 100000 = 1500000
// Ki: 0.01 × 10000000 = 100000
// Kd: 400.0 × 100000 = 40000000
```

### Interpreting the Gains

**Speed Kp = 15.0:** For each 1 RPM of speed error, add 15 mA of current command.
At 100 RPM error → 1500 mA command (which is near the maximum).

**Speed Ki = 0.01:** Integral gain. With 1.07 kHz PID rate:
```
iTerm += 0.01 × error  (per step)
At 100 RPM steady-state error:  iTerm grows at 1.0 mA/step × 1070 steps/s = 1070 mA/s
```
So the integral would drive 1000 mA in about 0.93 seconds of 100 RPM error.

**Speed Kd = 400.0:** For each 1 RPM/step change in speed → subtract 400 mA.
This heavily damps oscillations but requires clean speed measurement (noise = derivative spike).
The low-pass filter on `motor_rpm` is critical for making this work.

**Position Kp = 15.0:** Same as speed (15 mA per degree of position error).
At 1° error → 15 mA (weak). At 10° → 150 mA. At 67° → 1000 mA (clamp).

**Position Ki = 0.000003:** Nearly zero — the position loop is intentionally near-zero-integral
to avoid windup when the motor is blocked. Tiny integral just eliminates long-term steady-state
error under a constant torque load.

---

## 7.9 Multiple PID Gain Sets

The firmware stores 4 sets of speed PID gains and 4 sets of position PID gains:

```c
// mysys.c
int32_t speed_pid_int[3] = {1500000, 100000, 40000000};      // index 0 (active)
int32_t speed_pid_low_int[3]  = {500000, 50000, 10000000};   // index 1 (low speed)
int32_t speed_pid_mid_int[3]  = {1000000, 80000, 20000000};  // index 2 (mid speed)
int32_t speed_pid_high_int[3] = {2000000, 150000, 80000000}; // index 3 (high speed)
```

These are selectable via `speed_pid_index` (0–3). The idea is gain-scheduling: use more
aggressive gains at high speed where the plant dynamics change.

To switch gain sets via I2C, write the speed_pid_index to the appropriate register
(this is an extension not fully documented in the official protocol but visible in the code).

---

## 7.10 Step-Response Tuning Procedure

This procedure uses the OLED display and/or CAN telemetry (read FUNC_READBACK_SPEED or
FUNC_READBACK_POSITION).

### Speed Loop Tuning

1. **Set Ki = 0, Kd = 0.** Write via CAN: func 0x7021 = 0, func 0x7022 = 0.
2. **Apply a speed step:** 0 → 500 RPM. Motor ON.
3. **Monitor motor_rpm** via repeated reads of FUNC_READBACK_SPEED.
4. **Increase Kp** until the motor responds briskly. You'll see:
   - Too low: sluggish response, never reaches setpoint
   - Good: reaches setpoint in ~100–300 ms with slight overshoot
   - Too high: oscillates (hunting)
5. **Add Ki** gradually until steady-state error disappears (RPM stays at 500 without drifting).
6. **Add Kd** to reduce overshoot if needed (start at Kd = 10 × Kp).
7. **Verify** at different speeds (100 RPM, 1000 RPM, reversal).

### Position Loop Tuning

1. Same procedure: start Kp only.
2. Step 0° → 90°, watch `FUNC_READBACK_POSITION`.
3. Typical symptom of too-high Kp: oscillation around target (bouncing back and forth).
4. Kd helps damp this oscillation significantly.
5. Position loop often needs higher Kd relative to Kp compared to speed loops.

### Saving Results

After tuning:
```
// Via CAN:
CMD 18, func=0x7002, value=1  → save to flash

// Via I2C:
write 0xF0, 0x01
```

---

## 7.11 Common PID Problems and Fixes

| Symptom | Likely Cause | Fix |
|---------|-------------|-----|
| Motor oscillates at standstill | Kp too high | Reduce Kp by 2× |
| Motor doesn't reach setpoint | Ki too low or Kp too low | Increase Kp, add small Ki |
| Overshoot on speed steps | Kd too low or ramp limit too high | Increase Kd, reduce ramp |
| Noisy output (grinding sound) | Kd too high | Reduce Kd by 2×, check encoder noise |
| Slow response to disturbances | Ki too low | Increase Ki |
| Motor runs away | Wrong PID direction | Set `controllerDirection = REVERSE` |
| Integral keeps growing | Anti-windup not working | Check outMin/outMax are set |
| Setpoint change causes output spike | Derivative on error (not measurement) | Verify D-on-measurement is used |

---

## 7.12 Understanding the Foxboro PID Variant

The SmartKnob mode uses a simpler custom PD controller in `smart_knob.c`:

```c
#define FOC_PID_P 2500
#define FOC_PID_D 10

static float knob_pid(float error) {
    float output = FOC_PID_P * error - FOC_PID_D * (error - last_error);
    last_error = error;
    return output;
}
```

This is a velocity-form derivative (difference of consecutive errors). No integral term —
the SmartKnob applies a spring-like restoring force, not a steady-state-error-eliminating
force. Dead zones and endstops are handled separately.
