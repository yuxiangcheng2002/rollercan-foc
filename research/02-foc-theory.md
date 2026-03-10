# Chapter 02 — Field-Oriented Control Theory

## 2.1 The Core Idea

Field-Oriented Control (FOC), also called **vector control**, is a technique for controlling
AC/BLDC motors that transforms the control problem into something that looks like a simple DC
motor.

In a DC motor, torque is proportional to armature current, and you can change torque
instantly by changing that current. The brushes ensure the armature current is always 90° to
the field. In an AC/BLDC motor, we *simulate* this behavior mathematically:

1. Measure three-phase currents `ia, ib, ic`
2. **Clarke transform**: convert `(ia, ib, ic)` → `(iα, iβ)` — a 2D stationary frame
3. **Park transform**: convert `(iα, iβ)` → `(id, iq)` — a 2D frame rotating with the rotor
4. In the dq frame, `id` is the flux-producing component, `iq` is the torque-producing component
5. Run two independent PI controllers: one for `id` (target = 0), one for `iq` (target = desired torque)
6. **Inverse Park**: convert PI outputs `(ud, uq)` → `(uα, uβ)`
7. **Space Vector Modulation (SVM)**: generate PWM duty cycles from `(uα, uβ)`

The firmware in `motordriver.c` implements exactly this pipeline.

---

## 2.2 Clarke Transform

The Clarke transform converts three-phase quantities to a two-phase orthogonal stationary
coordinate system called the **αβ frame** (also called the **Clarke plane** or **stationary
reference frame**).

### The Math

For a balanced three-phase system where `ia + ib + ic = 0`:

```
iα = ia
iβ = (ib - ic) / √3
```

The full matrix form (for non-balanced or verification):
```
[iα]   [1      0     ] [ia]
[iβ] = [1/√3   2/√3  ] [ib]
[i0]   [1/√3  -2/√3  ] [ic]
```

The zero-sequence component `i0 = (ia + ib + ic) / 3` is zero for a balanced motor and is
discarded.

### Implementation in Firmware

```c
// motordriver.c — Clarke_Park()
iAlpha = (float32_t)currA;
iBeta  = (float32_t)(currB - currC) * 0.5773502692f;  // 1/√3 ≈ 0.5774
```

Note: The firmware uses `currA` directly as `iAlpha` (assumes balanced, `ia + ib + ic = 0`),
so `iAlpha = ia` and `iBeta = (ib - ic) / √3`.

The ADC measures phases A and B (via DRV8311 integrated current sense). Phase C is
reconstructed: `ic = -(ia + ib)` since the sum must be zero.

> ⚠️ **Gotcha:** The Clarke coefficients assume balanced three-phase currents. If the motor
> is saturated or the current sensing has offset errors, this assumption breaks and you get
> incorrect dq currents → hunting, oscillation, or runaway.

---

## 2.3 Park Transform

The Park transform converts the stationary αβ frame to a **rotating dq frame** that is
synchronized to the rotor position. In this frame, DC quantities represent steady-state
behavior — ideal for PI control.

### The Math

```
id =  iα × cos(θe) + iβ × sin(θe)
iq = -iα × sin(θe) + iβ × cos(θe)
```

Where `θe` is the **electrical angle** of the rotor.

In matrix form:
```
[id]   [ cos(θe)  sin(θe)] [iα]
[iq] = [-sin(θe)  cos(θe)] [iβ]
```

This is a rotation matrix — it rotates the αβ vector by `-θe`, effectively "de-spinning" the
coordinates so that a vector that rotates at the same rate as the rotor appears stationary.

### Implementation in Firmware

```c
// motordriver.c — Clarke_Park()
sinVal = sinf(eAngle_360 * 0.01745f);   // 0.01745 = π/180 (degrees to radians)
cosVal = cosf(eAngle_360 * 0.01745f);

id =  iAlpha * cosVal + iBeta * sinVal;
iq = -iAlpha * sinVal + iBeta * cosVal;
```

`eAngle_360` is the electrical angle in degrees (0–360), updated each FOC cycle from the
encoder.

---

## 2.4 The dq Frame Explained

In the rotor-aligned dq frame:

- **d-axis (direct):** aligned with the rotor flux (the permanent magnets)
  - `id` controls flux; normally regulated to **0** to avoid demagnetization and wasted current
  - For field weakening (above base speed), `id` is set to a *negative* value to oppose
    the permanent magnet flux

- **q-axis (quadrature):** 90° ahead of d-axis, aligned with back-EMF
  - `iq` directly controls torque: `T = (3/2) × p × λ_pm × iq`
  - This is what the outer speed/position loop commands

Since the d and q axes are mathematically orthogonal, their PI controllers are decoupled
in theory. In practice, cross-coupling terms exist (especially at high speed) but for the
D3504 at its operating speeds, the simple decoupled PI works fine.

---

## 2.5 PI Controllers in the dq Frame

With the dq transform applied, the motor looks like two independent first-order systems:

**d-axis loop:**
```
ud = Kp_d × (id_ref - id) + Ki_d × ∫(id_ref - id) dt
```
Target: `id_ref = 0` (unless field-weakening)

**q-axis loop:**
```
uq = Kp_q × (iq_ref - iq) + Ki_q × ∫(iq_ref - iq) dt
```
Target: `iq_ref` = commanded current (from outer speed/position loop, or directly in current mode)

### Firmware PI Constants

From `motordriver.c`:
```c
float32_t id_curr_pi_kp = 0.002f;
float32_t id_curr_pi_ki = 0.00005f;
float32_t id_curr_pi_errSumMax = 6.0f;

float32_t iq_curr_pi_kp = 0.0002f;
float32_t iq_curr_pi_ki = 0.0005f;
float32_t iq_curr_pi_errSumMax = 6.0f;
```

Notice `iq_curr_pi_kp` is 10× smaller than `id_curr_pi_kp` but `iq_curr_pi_ki` is 10× larger.
This reflects that torque (q-axis) tracking requires more integral action to eliminate
steady-state error, while d-axis flux regulation needs faster proportional response.

The PI result is clamped to ±6.4 (in `CurrentLoopCalc(6.4f)`), which limits the output
voltage command to a safe range.

---

## 2.6 Inverse Park Transform

After the PI controllers produce `ud` and `uq` (voltage commands in the dq frame), we must
convert back to the stationary αβ frame to generate actual winding voltages.

### The Math

```
uα = ud × cos(θe) - uq × sin(θe)
uβ = uq × cos(θe) + ud × sin(θe)
```

This is the transpose (= inverse for a rotation matrix) of the forward Park transform.

### Implementation in Firmware

```c
// motordriver.c — InversePark()
uAlpha = ud * cosVal - uq * sinVal;
uBeta  = uq * cosVal + ud * sinVal;
```

`cosVal` and `sinVal` were computed once in `Clarke_Park()` and reused here — good practice
for efficiency.

---

## 2.7 Space Vector Modulation (SVPWM)

SVPWM is the method that converts the desired voltage vector `(uα, uβ)` into PWM duty cycles
for the three half-bridges in the DRV8311.

### Why Not Simply Sinusoidal PWM?

Simple sinusoidal PWM can only use 57.7% of the DC bus voltage. SVPWM achieves **100/√3 ≈
115.5%** of the sinusoidal PWM amplitude by adding a third-harmonic injection. In practice,
this means SVPWM extracts ~15% more voltage from the same DC supply.

### The Voltage Hexagon

In the αβ plane, a three-phase inverter can produce 8 distinct voltage vectors:
- 6 active vectors: V1(100), V2(110), V3(010), V4(011), V5(001), V6(101)
- 2 zero vectors: V0(000), V7(111) — all low or all high

These form a regular hexagon. Any desired voltage vector inside the hexagon can be achieved
by time-multiplexing two adjacent active vectors and one zero vector within a PWM period.

### Sector Identification

The αβ plane is divided into 6 sectors (60° each). Determining which sector the desired
voltage vector falls in:

```c
// motordriver.c — SVMGenerate()
U1 =  uBeta;
U2 =  (SQRT3 * uAlpha - uBeta) / 2.0f;
U3 = (-SQRT3 * uAlpha - uBeta) / 2.0f;

a = (U1 > 0) ? 1 : 0;
b = (U2 > 0) ? 1 : 0;
c = (U3 > 0) ? 1 : 0;

n = (c << 2) + (b << 1) + a;  // n = 1..6
sector = sectormap[n];         // sectormap remaps to 1..6
```

### Duty Cycle Calculation (Sector 1 Example)

For sector 1, the two active vectors are V4 (t4) and V6 (t6):

```
t4 = (TS × √3 × U2) / Udc
t6 = (TS × √3 × U1) / Udc
t0 = (TS - t4 - t6) / 2     // zero vector time, split equally
```

Then the compare values for the three channels:
```
channel1 = t4 + t6 + t0
channel2 = t6 + t0
channel3 = t0
```

The firmware implements all six sectors in a switch statement, mapping `(channel1, channel2, channel3)`
to `TIM1->CCR1, CCR2, CCR3`.

> ⚠️ **Gotcha:** Note the channel assignment at the end:
> ```c
> TIM1->CCR1 = channel3;   // Phase C
> TIM1->CCR2 = channel2;   // Phase B
> TIM1->CCR3 = channel1;   // Phase A
> ```
> The channels are *swapped* relative to the computation variables. This swapping is a
> hardware-specific choice to match motor phase wiring.

### Voltage Limiting

Before calling InversePark, the firmware applies a voltage limit:

```c
// motordriver.c — vbusLimitCalc()
limitUD = LIMIT * min(udc, LIMIT_UDC)    // LIMIT = 0.9/√3 ≈ 0.5196
limitUQ = sqrt(limitUD² - ud²)           // circular voltage limit

if (ud > limitUD)  ud = limitUD;
if (uq > limitUQ)  uq = limitUQ;
```

This enforces `ud² + uq² ≤ (LIMIT × Vbus)²`, keeping the output voltage vector within the
inscribed circle of the hexagon for reliable modulation.

---

## 2.8 FOC vs Trapezoidal Commutation — Comparison

| Aspect | Trapezoidal (6-step) | FOC (Sinusoidal) |
|--------|---------------------|-----------------|
| Commutation events | 6 per electrical cycle | Continuous |
| Torque ripple | High (30–100% p-p) | Very low (<5% with good encoder) |
| Efficiency | Lower (harmonics) | Higher (~5–15% better) |
| Noise | Loud at low speed | Quiet at all speeds |
| Low-speed torque | Poor | Excellent |
| Position sensor required | Hall sensor (1°/pole-pair) | High-res encoder (0.02° mechanical) |
| Computation | Simple | More complex (transforms, SVM) |
| Current control | No (voltage control only) | Yes (direct Iq control) |

For a device like RollerCAN — used in robotic joints, dials, and precision actuators — FOC is
the only viable choice.

---

## 2.9 Complete FOC Signal Flow

```
Encoder → θe (electrical angle) ──────────────────────────┐
                                                            │ cos(θe), sin(θe)
ADC → ia, ib ──► [Clarke] ──► iα, iβ ──► [Park] ──► id ──► [PI_d] ──► ud ──►[Inv.Park]──► uα ──► [SVM] ──► CCR1/2/3
                                              └──────► iq ──► [PI_q] ──► uq ──►           ─► uβ ──►
                                                       ▲
                                                  iq_ref (from outer loop)
```

This entire pipeline runs in `MotorDriverProcess()`, called from `Loop_FOC()` every 3
TIM1 update events (approximately every 255 μs at the configured clock rate).

---

## 2.10 Summary of Key Formulas

```
Clarke:
  iα = ia
  iβ = (ib - ic) / √3

Park:
  id =  iα·cos(θe) + iβ·sin(θe)
  iq = -iα·sin(θe) + iβ·cos(θe)

Inverse Park:
  uα = ud·cos(θe) - uq·sin(θe)
  uβ = uq·cos(θe) + ud·sin(θe)

Torque:
  T = (3/2) × p × λ_pm × iq

Voltage limit:
  ud² + uq² ≤ (0.9/√3 × Vbus)²
```

The next chapter adds the outer control loops (velocity, position) that command `iq_ref` to
achieve the desired motor behavior.
