# Chapter 11 — Smartknob-Style Haptics with RollerCAN

This chapter covers everything needed to turn the RollerCAN into a haptic actuator that can
render virtual detents, end stops, friction, and texture — the same capability demonstrated
by Scott Bezek's smartknob project, but running on RollerCAN hardware.

---

## 11.1 What "Haptic Feedback" Means for a Motorized Knob

Haptic feedback in a motorized knob/joint means using the motor's torque output to simulate
the feel of mechanical features that don't physically exist. The user turns or pushes against
the shaft, and the firmware generates carefully timed current commands that create the
*sensation* of:

| Effect | Description | Mechanism |
|--------|-------------|-----------|
| **Detents / click stops** | Discrete snap positions, like a selector switch | Sinusoidal restoring torque near each detent |
| **End stops** | Hard limits at configurable angles | Spring-like restoring torque beyond threshold |
| **Friction simulation** | Continuous drag that resists motion | Velocity-proportional damping current |
| **Coarse texture** | Periodic "roughness" during rotation | Low-frequency periodic torque modulation |
| **Fine texture** | High-frequency buzz at specific positions | High-freq oscillation added to Iq command |
| **Inertia simulation** | Feels heavy or light | Feed-forward torque proportional to angular accel |

All of these work by injecting a computed torque command into the **current loop** — the
innermost, fastest loop in the three-loop cascade described in Chapter 03. The physics is
simple: if you command Iq proportional to the desired tangential force at the shaft, the
motor produces that force.

---

## 11.2 The SmartKnob Project — Implementation Reference

The [smartknob project](https://github.com/scottbez1/smartknob) by Scott Bezek is the
canonical open-source reference for haptic knob design. It uses an ESP32-S3 with a
SimpleFOC-based stack and a GBM5208 gimbal motor. The key insight from smartknob is:

> **Haptics are not a velocity or position controller problem — they are a torque injection
> problem.** The motor runs in torque/current mode, and the application layer computes the
> desired torque from the current angle and haptic mode.

### 11.2.1 Detent Profile: The Sinusoidal Snap Curve

Smartknob implements detents with a sinusoidal torque profile. For a knob with `N` evenly
spaced detents over a full revolution:

1. Divide the full rotation (2π rad) into `N` equal sectors; each sector has width
   `δ = 2π / N` radians.
2. For any angle `θ` (mechanical), find the nearest detent center `θ_d`:
   ```
   θ_d = round(θ / δ) × δ
   ```
3. Compute the angle error from the nearest detent:
   ```
   θ_err = θ - θ_d        (range: -δ/2 to +δ/2)
   ```
4. Compute the restoring torque:
   ```
   τ = -A × sin(π × θ_err / (δ/2))
       = -A × sin(2π × θ_err / δ)
       = -A × sin(N × θ_err)     [when δ = 2π/N]
   ```
   where `A` is the detent amplitude in Newton-meters.

The negative sign means the torque **opposes** displacement from the detent center — it pulls
the knob toward the nearest click position. The sinusoidal shape is important: it provides
maximum snap force at the midpoint between detents and zero force exactly at each detent
(stable equilibrium) and exactly between detents (unstable equilibrium, the "over-center"
point).

### 11.2.2 Snap Strength vs. Detent Count Tradeoffs

**More detents → less perceptible snap per detent:**
- With N=24 detents, each detent spans 15°. The angular region where snap force is felt is
  wide — easy to feel even with a low amplitude.
- With N=200 detents, each detent spans 1.8°. The snap region is narrow. Higher amplitude
  needed, but the motor may not have enough bandwidth to deliver it.

**Practical limits (RollerCAN-specific):**
- Encoder resolution: 14-bit = 16384 counts/rev → 1 count = 0.022°
- Per detent for N=100: 164 counts → safely resolvable
- Per detent for N=200: 82 counts → borderline; encoder noise may cause phantom detents
- Per detent for N=500: 33 counts → too noisy; detents will feel mushy

**Rule of thumb:** Keep at least 100 encoder counts per detent period for clean haptic feel.
For the TLI5012BE1000 at 14-bit (16384 counts/rev), this caps clean detent count at
**~160 detents** — practical max is **~100** with comfortable margin.

---

## 11.3 Mapping SmartKnob Haptics to RollerCAN Firmware

### 11.3.1 Which Control Loop to Hook Into

The RollerCAN firmware has three loops (see Chapter 03 and 05):

| Loop | Timer event | Rate (approx) | Task |
|------|-------------|----------------|------|
| `Loop_FOC()` | Every 3 TIM1 updates | ~3.9 kHz | Clarke/Park, SVM, Iq/Id PI |
| `Loop_Control()` | Every 10 TIM1 updates | ~1.18 kHz | Speed/position PID |
| Outer dispatch | Every 11 TIM1 updates | ~1.07 kHz | CAN/I2C command processing |

**For haptics, the correct injection point is `Loop_Control()` or a new `Loop_Haptic()`
called at the same rate, which writes directly to `iq_curr_pi_target`.**

Do NOT inject into `Loop_FOC()` — that loop is locked to the FOC math cycle and has tight
timing. Injecting non-FOC torque commands there adds jitter and risks destabilizing the
current controller.

Do NOT use the outer position PID loop — it's too slow (~1 kHz) and is designed for
set-point tracking, not force rendering.

The haptic engine belongs at the **velocity/position control layer**: it reads the current
angle, computes the desired torque, and writes `iq_curr_pi_target` directly, bypassing or
augmenting the normal position/speed PID output.

### 11.3.2 Haptic Mode Architecture

Add a haptic mode enum to the firmware:

```c
// haptic.h
typedef enum {
    HAPTIC_MODE_OFF        = 0,  // Motor off, no torque
    HAPTIC_MODE_DETENTS    = 1,  // Virtual click stops
    HAPTIC_MODE_END_STOPS  = 2,  // Bounded range with spring walls
    HAPTIC_MODE_FRICTION   = 3,  // Damping only (no detents)
    HAPTIC_MODE_TEXTURE    = 4,  // High-frequency texture rendering
    HAPTIC_MODE_FREEWHEEL  = 5,  // Back-driveable, motor coasts
} HapticMode_t;

typedef struct {
    HapticMode_t  mode;
    int32_t       detent_count;     // Number of detents (N)
    float         detent_strength;  // Amplitude A (N·m), e.g. 0.02 to 0.060
    float         detent_width_pct; // Fraction of detent period that snaps (0.0–1.0)
    float         end_stop_min_deg; // Minimum angle (degrees)
    float         end_stop_max_deg; // Maximum angle (degrees)
    float         end_stop_stiffness; // Spring constant k (N·m/rad)
    float         friction_coeff;   // Damping coefficient (N·m·s/rad)
    float         texture_freq_hz;  // Texture oscillation frequency
    float         texture_amp;      // Texture amplitude (N·m)
} HapticConfig_t;
```

The haptic engine runs as a function called from `Loop_Control()` (or at the same rate):

```c
// haptic.c
extern HapticConfig_t g_haptic;    // set via CAN/I2C
extern float          g_position;  // mechanical position in radians (from encoder)
extern float          g_velocity;  // mechanical velocity in rad/s

float haptic_compute_torque(void) {
    float torque = 0.0f;

    switch (g_haptic.mode) {
        case HAPTIC_MODE_DETENTS:
            torque = haptic_detent_torque();
            break;
        case HAPTIC_MODE_END_STOPS:
            torque = haptic_end_stop_torque();
            break;
        case HAPTIC_MODE_FRICTION:
            torque  = -g_haptic.friction_coeff * g_velocity;
            break;
        case HAPTIC_MODE_TEXTURE:
            torque  = haptic_texture_torque();
            break;
        default:
            break;
    }

    return torque;
}
```

---

## 11.4 Detent Force Calculation in C

```c
#include <math.h>

// Compute restoring torque toward nearest detent.
// theta    : current mechanical angle in radians
// N        : number of evenly spaced detents (e.g. 12 for clock positions)
// amplitude: peak snap torque in N·m (e.g. 0.03 for a firm click)
// Returns  : torque command in N·m (positive = CCW)
float haptic_detent_torque_ex(float theta, int N, float amplitude) {
    if (N <= 0) return 0.0f;

    const float TWO_PI = 6.28318530718f;
    float detent_period = TWO_PI / (float)N;   // radians per detent

    // Wrap theta into [0, 2π)
    float th = fmodf(theta, TWO_PI);
    if (th < 0.0f) th += TWO_PI;

    // Find angle error from nearest detent
    float theta_d = roundf(th / detent_period) * detent_period;
    float theta_err = th - theta_d;

    // Wrap error into [-δ/2, +δ/2]
    if (theta_err >  detent_period * 0.5f) theta_err -= detent_period;
    if (theta_err < -detent_period * 0.5f) theta_err += detent_period;

    // Sinusoidal restoring torque: pulls toward nearest detent
    // Phase maps error in [-δ/2, +δ/2] → phase in [-π, +π]
    float phase = theta_err * TWO_PI / detent_period;
    return -amplitude * sinf(phase);
}

// Wrapper using global haptic config
float haptic_detent_torque(void) {
    return haptic_detent_torque_ex(
        g_position,
        g_haptic.detent_count,
        g_haptic.detent_strength
    );
}
```

**Converting torque to Iq current:**
The motor torque constant `Kt` (in N·m/A) relates torque to q-axis current:
```
Iq = τ / Kt
```
For the D3504 200KV motor, `Kt = 1 / (Kv × 2π/60) ≈ 1 / (200 × 0.1047) ≈ 0.0477 N·m/A`.

To produce 0.03 N·m detent torque: `Iq = 0.03 / 0.0477 ≈ 0.63 A` — within the RollerCAN's
1A burst limit. Good. Peak torque capability sets max detent amplitude.

**Integration into `Loop_Control()`:**
```c
// In mysys.c, inside Loop_Control()
if (g_haptic.mode != HAPTIC_MODE_OFF) {
    float haptic_torque = haptic_compute_torque();
    // Convert N·m to firmware current units (mA × 1000)
    // Kt = 0.0477 N·m/A → Iq_mA = torque / Kt * 1000
    float iq_haptic_ma = (haptic_torque / KT_MOTOR) * 1000.0f;
    iq_curr_pi_target = (int32_t)iq_haptic_ma;  // override position PID output
} else {
    // Normal position/speed PID path
    // ... existing code ...
}
```

---

## 11.5 Virtual End Stops

End stops provide a spring-wall effect: the motor feels free in the allowed range and pushes
back hard if the user tries to go beyond the limit.

```c
// Virtual end stop: spring force pushes back when angle exceeds limits
// theta_min_rad, theta_max_rad: allowed range
// k: spring stiffness in N·m/rad (e.g. 2.0 for a stiff wall)
float haptic_end_stop_torque(void) {
    float theta = g_position;
    float theta_min = g_haptic.end_stop_min_deg * DEG_TO_RAD;
    float theta_max = g_haptic.end_stop_max_deg * DEG_TO_RAD;
    float k        = g_haptic.end_stop_stiffness;
    float torque   = 0.0f;

    if (theta < theta_min) {
        // Below minimum: push CCW force (positive torque)
        torque = -k * (theta - theta_min);   // positive, pushes back
    } else if (theta > theta_max) {
        // Above maximum: push CW force (negative torque)
        torque = -k * (theta - theta_max);   // negative, pushes back
    }

    // Optionally combine with detents inside the allowed range
    if (g_haptic.detent_count > 0 &&
        theta >= theta_min && theta <= theta_max) {
        torque += haptic_detent_torque();
    }

    return torque;
}
```

The general form of the spring wall is:
```
F = -k × (θ - θ_limit)   when θ > θ_max
F = -k × (θ - θ_limit)   when θ < θ_min  (same formula, opposite sign due to subtraction)
F = 0                     otherwise
```

**Choosing k:** For a "hard" end stop at RollerCAN's 1A burst limit (≈ 0.065 N·m), you want
the spring to saturate within ~5° past the limit:
```
k = 0.065 N·m / (5° × π/180) ≈ 0.74 N·m/rad
```
A value of k = 0.5–1.0 N·m/rad gives a firm but not abrupt end stop.

---

## 11.6 Texture Rendering

Texture rendering adds high-frequency oscillation to the torque command, creating the
sensation of roughness or granularity at specific angular positions.

### Basic texture (position-triggered oscillation):

```c
// Texture: sinusoidal oscillation at fixed spatial frequency
// texture_freq_hz interpreted as "cycles per revolution"
float haptic_texture_torque(void) {
    // Spatial frequency: oscillations per revolution
    float spatial_freq = g_haptic.texture_freq_hz;  // e.g. 50.0 = 50 bumps/rev
    float phase = g_position * spatial_freq;         // dimensionless phase
    return g_haptic.texture_amp * sinf(phase);
}
```

**Spatial vs. temporal frequency:**
Texture feels like bumps if the frequency is spatial (bumps/revolution) rather than temporal
(Hz). At 1 rev/sec rotation, spatial=50 gives 50 bumps/sec = 50 Hz — perceptible as a buzzy
texture. At faster rotation, it feels rougher (more bumps/sec).

### Combining texture with detents:

Both effects can be summed — the detent snap dominates when near a detent, texture adds fine
grain everywhere:
```c
torque = haptic_detent_torque() + 0.3f * haptic_texture_torque();
```

---

## 11.7 Latency Requirements and RollerCAN Achievability

### Why latency matters for haptics

A haptic device needs to render force **before** the user notices a discrepancy between what
they feel and what they see/expect. The human tactile system detects force transients down to
~1 ms latency. For a realistic detent snap, the torque command must be updated fast enough
that the "over-center" transition is crisp.

**Rule of thumb:** Haptic force update rate ≥ 1 kHz for acceptable quality, ≥ 3 kHz for
excellent quality.

The current loop bandwidth is more critical: a slow current loop means the motor doesn't
actually *achieve* the commanded torque promptly.

| Requirement | Value | RollerCAN | Status |
|-------------|-------|-----------|--------|
| Haptic compute rate (detent engine) | ≥ 1 kHz | `Loop_Control()` at ~1.18 kHz | ✅ Marginal |
| Current loop bandwidth | ≥ 5 kHz (ideal ≥ 10 kHz) | `Loop_FOC()` at ~3.9 kHz | ⚠️ Limited |
| Encoder read latency | < 100 µs | SPI SSC, ~10 µs per read | ✅ |
| CAN/I2C command latency | < 5 ms | CAN at 1 Mbit/s ≈ 0.1 ms per frame | ✅ |

**The limiting factor on RollerCAN is Loop_FOC at ~3.9 kHz.** This is sufficient for
detents with N ≤ 24 and moderate amplitude. For very crisp, high-detent-count haptics
(N > 50), a higher PWM frequency would improve feel.

### Increasing Loop_FOC rate

The TIM1 PWM period is set to 1000 counts at 170 MHz → ~11.8 kHz PWM, with `Loop_FOC`
running every 3 updates = ~3.9 kHz. To push to ~5.8 kHz:

```c
// In motordriver.c / TIM1 init:
// Change ARR from 999 to 1499 → smaller ARR means higher frequency
// BUT: lower ARR means fewer PWM resolution counts. Test carefully.
htim1.Init.Period = 1499;  // ~5.7 kHz PWM → Loop_FOC at ~5.7/3 = 1.9 kHz
// Or run Loop_FOC every 2 updates instead of 3:
// In mysys.c, change the divider from 3 to 2
```

Alternatively, bump `TIM1` to run at full 170 MHz / 1000 = 170 kHz PWM with center-aligned
count, and run Loop_FOC every 8 TIM1 events for ~10.6 kHz — this requires DRV8311 to be
reconfigured for the new deadtime.

---

## 11.8 CAN / I2C Interface Extensions for Haptic Control

The existing protocol (Chapter 06) needs new commands for haptic configuration.

### Proposed new I2C registers (append to existing 0x64 register map):

| Register | Size | Description |
|----------|------|-------------|
| 0xC0 | 1 byte | Haptic mode (0=off, 1=detents, 2=end_stops, 3=friction, 4=texture) |
| 0xC1 | 2 bytes | Detent count (uint16, little-endian) |
| 0xC3 | 4 bytes | Detent strength (float32, N·m) |
| 0xC7 | 4 bytes | End stop min angle (float32, degrees) |
| 0xCB | 4 bytes | End stop max angle (float32, degrees) |
| 0xCF | 4 bytes | End stop stiffness k (float32, N·m/rad) |
| 0xD3 | 4 bytes | Friction coefficient (float32, N·m·s/rad) |
| 0xD7 | 4 bytes | Texture spatial frequency (float32, cycles/rev) |
| 0xDB | 4 bytes | Texture amplitude (float32, N·m) |

### Proposed CAN commands (using CMD 18 write, new func codes):

```
Func 0x8001 → Write haptic mode (int32: 0–5)
Func 0x8002 → Write detent count (int32)
Func 0x8003 → Write detent strength (float32 encoded as int32 × 1000000)
Func 0x8004 → Write end stop min angle (float32 × 100)
Func 0x8005 → Write end stop max angle (float32 × 100)
Func 0x8006 → Write end stop stiffness (float32 × 100)
Func 0x8007 → Write friction coefficient (float32 × 100)
Func 0x8008 → Write texture spatial frequency (float32 × 10)
Func 0x8009 → Write texture amplitude (float32 × 1000000)
```

### Example: configure a 12-detent knob over CAN

```python
import can
bus = can.interface.Bus(channel='can0', bustype='socketcan', bitrate=1000000)

NODE_ID = 0xA8
HOST_ID = 0xFF
CMD_WRITE = 18

def write_func(func, value):
    arb_id = (CMD_WRITE << 24) | (HOST_ID << 8) | NODE_ID
    data = [func & 0xFF, (func >> 8) & 0xFF, 0, 0,
            value & 0xFF, (value >> 8) & 0xFF,
            (value >> 16) & 0xFF, (value >> 24) & 0xFF]
    msg = can.Message(arbitration_id=arb_id, data=data, is_extended_id=True)
    bus.send(msg)

write_func(0x8001, 1)           # mode = DETENTS
write_func(0x8002, 12)          # 12 detents
write_func(0x8003, 30000)       # strength = 0.030 N·m (× 1000000 encoding)
```

---

## 11.9 Gotchas and Failure Modes

### Encoder resolution caps usable detent count

The TLI5012BE1000 gives 14-bit = 16384 counts/rev. Per detent at N detents:

| N (detents) | Counts/detent | Reliable? |
|-------------|---------------|-----------|
| 12 | 1365 | ✅ Excellent |
| 24 | 682 | ✅ Good |
| 60 | 273 | ✅ Good |
| 100 | 164 | ✅ OK |
| 200 | 82 | ⚠️ Marginal |
| 500 | 33 | ❌ Unreliable |

**Practical limit: ~100 detents** for clean feel. Beyond this, quantization noise creates
"phantom detents" or mushy snap.

### Current loop bandwidth vs. perceived crispness

If `Loop_FOC` runs at 3.9 kHz and the haptic command changes rapidly (snap transition), the
actual torque lags behind the command by up to ~250 µs. At typical knob rotation speeds
(~2 rad/s), this corresponds to ~0.5° of angular lag in the snap — barely noticeable for
casual use, but perceptible in precision applications.

**Mitigation:** Increase `Loop_FOC` rate (see §11.7), or implement snap-through prediction
(detect when the user is crossing a detent midpoint and pre-load the Iq setpoint).

### Motor cogging superimposed on haptic feel

The D3504 has some cogging torque (~5–10% of rated torque). At slow rotation in haptic mode,
cogging creates spurious texture. Use the anti-cogging LUT from Chapter 09 to subtract it
before the haptic injection:

```c
float iq_haptic = haptic_compute_torque() / KT_MOTOR * 1000.0f;
float iq_anticogg = cogging_lut[eAngle_360];  // from anti-cogging calibration
iq_curr_pi_target = (int32_t)(iq_haptic + iq_anticogg);
```

### Integral windup in coexisting PID

If position/speed PID integrators are still active while haptic mode is running, accumulated
integral wind-up will fight the haptic torque injection. **Solution:** When entering haptic
mode, zero all PID integrators and place speed/position PIDs in MANUAL mode (see
`smart_knob.c` Foxboro method in Chapter 07).

### Overcurrent protection trips during strong snaps

The DRV8311 OCP threshold is ~1.5A. A strong detent with amplitude ≥ 0.065 N·m requires
Iq ≥ 1.36 A — very close to OCP. Add a software clamp:

```c
#define HAPTIC_IQ_MAX_MA  900   // Leave 100 mA margin below 1A burst limit
iq_curr_pi_target = CLAMP(iq_curr_pi_target, -HAPTIC_IQ_MAX_MA, HAPTIC_IQ_MAX_MA);
```

---

## 11.10 SmartKnob Feature Parity Mapping

| SmartKnob feature | SmartKnob implementation | RollerCAN equivalent |
|-------------------|--------------------------|----------------------|
| Detents | SimpleFOC `move()` with snap offset | `haptic_detent_torque()` → `iq_curr_pi_target` |
| End stops | Spring force beyond angle limits | `haptic_end_stop_torque()` |
| Freewheel mode | Zero torque, coast | `HAPTIC_MODE_FREEWHEEL`, motor disabled |
| Bounded no-detents | End stops only, smooth inside | `HAPTIC_MODE_END_STOPS`, detent_count=0 |
| USB config | Serial JSON config | CAN func codes 0x8001–0x8009 |
| Display integration | ESP32 LVGL screen | M5Stack STM32 128×64 OLED (`u8g2`) |
| Multi-mode switching | Rotary button press | CAN CMD → mode register 0xC0 |

RollerCAN's advantage over the smartknob reference is the **FDCAN interface** — it can be
commanded from a host controller in real time at ≤0.1 ms latency, enabling dynamic haptic
profile switching synchronized to application state.

---

## Summary

- Haptic feedback on RollerCAN is implemented by injecting a computed torque command into
  `iq_curr_pi_target` from a haptic engine running at the `Loop_Control()` rate (~1.18 kHz).
- Detent snap force follows `τ = -A × sin(2π × θ_err / δ)`, where `δ = 2π/N`.
- Virtual end stops use a linear spring model: `F = -k × (θ - θ_limit)` beyond limits.
- Texture rendering adds spatial-frequency sinusoidal torque.
- Encoder resolution (14-bit / 16384 counts/rev) limits clean detent count to ~100.
- Current loop rate (~3.9 kHz) is adequate for casual haptics; increase for precision use.
- New CAN/I2C registers (0xC0–0xDB, func codes 0x8001–0x8009) allow runtime configuration.
- Anti-cogging calibration (Chapter 09) and integral reset are required for clean haptic feel.
