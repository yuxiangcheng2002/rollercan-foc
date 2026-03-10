# Reading Guide — RollerCAN FOC Research Notes

This document describes what each chapter covers, what you need to know before reading it,
and what reading order makes sense for different goals.

---

## Chapter Summaries

### Chapter 01 — BLDC Fundamentals
**File:** `01-bldc-fundamentals.md`

Covers the physics of brushless DC motors from first principles: stator winding geometry,
permanent-magnet rotor, back-EMF generation, torque production via Lorentz force, and the
commutation problem. Explains the KV rating (200 KV = 200 RPM/V unloaded), the D3504 motor's
7-pole-pair structure, and why BLDC beats brushed DC in efficiency and longevity.

**Prerequisites:** Basic electricity (V = IR), nothing else.
**Read before:** Chapter 02.

---

### Chapter 02 — FOC Theory
**File:** `02-foc-theory.md`

The mathematical core of Field-Oriented Control. Derives Clarke transform (3-phase → αβ),
Park transform (αβ → dq rotating frame), explains d/q axis decoupling, inverse transforms,
and Space Vector Modulation (SVPWM). Shows why FOC produces smoother torque than trapezoidal
6-step commutation and how it achieves maximum torque-per-amp.

**Prerequisites:** Chapter 01, basic linear algebra, trigonometry.
**Read before:** Chapter 03.

---

### Chapter 03 — Three-Loop Cascade Control
**File:** `03-three-loop-control.md`

Explains the three nested control loops: current (innermost, ~10 kHz), velocity, and position
(outermost). Covers bandwidth separation rule, PI vs PID selection per loop, feedforward
torque, anti-windup strategies, and step-response tuning methodology. Maps each loop to actual
firmware code in `mysys.c` and `motordriver.c`.

**Prerequisites:** Chapters 01–02, basic control theory (what a PID is).
**Read before:** Chapter 07.

---

### Chapter 04 — Hardware Overview
**File:** `04-hardware-overview.md`

Complete hardware teardown: STM32G431CBU6 peripheral map (TIM1 center-aligned PWM, FDCAN1,
SPI1 for encoder, I2C1 slave, ADC1 with DMA), DRV8311 gate driver internals (integrated
current sense amplifiers, SPI configuration, bootstrap supply), TLI5012BE1000 magnetic
encoder (SSC protocol, 14-bit angle register, CRC), power stage topology, and pin assignments
derived from firmware GPIO init.

**Prerequisites:** Basic electronics, Chapter 01.
**Read before:** Chapter 05.

---

### Chapter 05 — Firmware Architecture
**File:** `05-firmware-architecture.md`

Walks through the actual repo structure file-by-file. Traces the execution flow: `main()`
startup, `InitMysys()`, TIM1 update ISR (`TIM1_UP_TIM16_IRQHandler`), `Loop_FOC()` at
~17 kHz, `Loop_Control()` at ~5.7 kHz, outer PID dispatch at ~1.5 kHz. Covers the encoder
read path, Clarke/Park in `MotorDriverProcess()`, PID calls in `speed_pid()`/`pos_pid()`,
CAN/I2C interrupt handlers, OLED rendering, WS2812 LED control, and SmartKnob integration.

**Prerequisites:** Chapters 03–04, C embedded programming basics.
**Read before:** Chapters 06–08.

---

### Chapter 06 — CAN & I2C Protocol Reference
**File:** `06-can-i2c-protocols.md`

Complete protocol specification derived from firmware source. CAN frame format: 29-bit
extended ID layout `[cmd_id:8][option:16][node_id:8]`, command table (IDs 0–18), feedback
frame format (RPM, position, current, voltage). Full I2C register map for address 0x64:
control registers (0x00–0x0F), setpoint registers (speed 0x40–0x43, position 0x80–0x83,
current 0xB0–0xB3), readback registers, PID tuning registers, and special command bytes
(0xF0–0xFF).

**Prerequisites:** Chapter 05, basic CAN/I2C knowledge.

---

### Chapter 07 — PID Implementation in Embedded C
**File:** `07-pid-implementation.md`

Deep dive into the `PID_Controller` library (modified Brett Beauregard / Trent Cleghorn).
Covers the discrete PID algorithm with derivative-on-measurement, output ramping, anti-windup
via integral clamping, Foxboro method (from `smart_knob.c`), MANUAL/AUTOMATIC mode switching
with bumpless transfer. Shows the actual default PID constants from firmware, explains the
integer encoding (×100000 for Kp, ×10000000 for Ki), and provides a systematic step-response
tuning procedure.

**Prerequisites:** Chapter 03.

---

### Chapter 08 — Editing the Firmware
**File:** `08-editing-the-firmware.md`

Practical guide: toolchain setup (STM32CubeIDE and arm-none-eabi-gcc Makefile approach),
Keil MDK setup (the repo ships `.uvprojx` files), SWD flashing with ST-Link/J-Link,
bootloader considerations (application starts at 0x08002000), common modifications (changing
PID defaults, adding CAN commands, changing PWM frequency, modifying current limits), and
safe rebuilding/flashing workflow.

**Prerequisites:** Chapter 05, C programming, basic embedded toolchain knowledge.

---

### Chapter 09 — Advanced Topics
**File:** `09-advanced-topics.md`

Covers: field weakening for operation above base speed, cogging torque compensation via
look-up table injection, thermal management (0.5A continuous / 1A burst, DRV8311 thermal
shutdown), encoder calibration procedure (electrical angle offset), multi-motor CAN bus
topology (node IDs 0–254, 0xFE = broadcast), slip-ring electrical considerations for
continuous rotation, and CAN baud rate selection.

**Prerequisites:** Chapters 02–05.

---

### Chapter 10 — Practical Examples
**File:** `10-practical-examples.md`

Runnable examples: robotic joint with position control (Arduino + M5Stack library), continuous
rotation speed control, CAN multi-motor synchronization, reading telemetry over I2C, custom
trapezoidal motion profiles, integrating with MicroPython on M5Stack Core2, and a step-by-step
first-power-on checklist.

**Prerequisites:** Chapter 06 (protocol reference).

---

### Chapter 11 — Smartknob-Style Haptics with RollerCAN
**File:** `11-haptic-design.md`

Covers the full design of a haptic feedback engine for the RollerCAN, inspired by the
smartknob open-source project. Topics: what haptic feedback means for a motorized knob
(virtual detents, snap points, end stops, friction simulation, texture rendering); the
sinusoidal detent snap curve (`τ = -A × sin(2π × θ_err / δ)`) and how it produces realistic
click-stop feel; detent strength vs. detent count tradeoffs and encoder resolution limits
(14-bit / 16384 counts/rev → max ~100 clean detents); implementation architecture in STM32
firmware (inject `iq_curr_pi_target` from a haptic engine in `Loop_Control()`); complete C
code for detent torque calculation; virtual end stop spring model; texture rendering via
spatial-frequency sinusoidal current injection; latency analysis (haptic engine at ~1.18 kHz,
current loop at ~3.9 kHz); new CAN/I2C registers for haptic mode switching and parameter
configuration; and gotchas including integral windup, cogging superposition, and overcurrent
protection.

**Prerequisites:** Chapters 03, 05, 07, 09.
**Read before:** Chapter 12 (for a complete wearable haptic device design).

---

### Chapter 12 — Speed Reducers for Direct-Drive Hand Interaction
**File:** `12-torque-amplification.md`

Covers torque amplification strategies to make RollerCAN useful for wearable hand haptics.
The D3504 motor's burst torque (0.065 N·m) produces only ~2.2 N at a 30 mm fingertip lever —
marginal for strong haptic feedback. This chapter targets 0.5–2.0 N·m at the output shaft via
a 5:1–15:1 speed reducer. Four reducer types analyzed in depth: (1) **Planetary gearbox** —
ratios 3:1–10:1, off-shelf, moderate backlash, backdriveable at low ratios; (2) **Cycloidal
drive** — ratios 6:1–100:1, near-zero backlash, same OD as motor, backdriveable below 20:1,
DIY-printable; (3) **Harmonic drive** — zero backlash, ultra-compact, but NOT backdriveable
at useful ratios — avoid for haptics; (4) **Capstan drive** (cable/tendon) — 5:1–20:1,
near-zero backlash, best backdrivability, no added inertia, motor mounts remotely on wrist.
Includes a full comparison table, torque budget worked example (8:1 capstan → 0.504 N·m →
16.8 N at 30 mm lever), reflected inertia analysis (`J = N² × J_motor`), backdrivability
math, 3D-printable design references, and firmware changes for gear-ratio-scaled position
and haptic engine.

**Prerequisites:** Chapter 11 (haptic engine context helpful but not required).
**Recommended after:** Chapter 11.

---

## Recommended Reading Orders

### Path A — "I'm new to FOC"
```
01 → 02 → 03 → 04 → 05 → 06 → 10
```
Then 07 when you need to tune, 08 when you want to modify firmware, 09 for production.

### Path B — "I know FOC, I want to hack the firmware"
```
04 → 05 → 06 → 08
```
Then 07 for PID tuning, 09 for edge cases.

### Path C — "I just want to use it over CAN/I2C"
```
06 → 10
```
That's all you need.

### Path D — "I'm debugging a motor control problem"
```
03 → 07 → 05 (ISR timing section)
```

### Path E — "I want to build a haptic knob / wearable haptic device"
```
03 → 05 → 09 → 11 → 12
```
Chapter 11 gives you the firmware haptic engine; Chapter 12 tells you which reducer to use
and how to size it. Read Chapter 06 for CAN/I2C haptic command integration.

---

## Key Numbers to Remember

| Parameter | Value | Source |
|-----------|-------|--------|
| PWM period (TS) | 1000 counts → ~85 μs (≈11.8 kHz) | `motordriver.c` |
| Loop_FOC rate | Every 3 TIM1 updates → ~3.9 kHz | `mysys.c` |
| Loop_Control rate | Every 10 TIM1 updates → ~1.18 kHz | `mysys.c` |
| PID compute rate | Every 11 TIM1 updates → ~1.07 kHz | `mysys.c` |
| Encoder resolution | 16384 counts/rev (14-bit) | TLI5012BE1000 |
| Motor pole pairs | 7 | D3504 datasheet / firmware `eangle_get` calc |
| I2C address | 0x64 (default, configurable) | `i2c.h`, `main.c` |
| CAN default node ID | 168 (0xA8) | `fdcan.c` |
| Max phase current | 1200 mA (real) / 1500 ADC units | `motordriver.c` |
| Voltage limit | 24 V hard cap in software | `motordriver.c` |
| OVP threshold | ~18 V (vol_lpf > 1800, ÷100) | `mysys.c` |
