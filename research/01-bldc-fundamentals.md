# Chapter 01 — BLDC Motor Fundamentals

## 1.1 What Is a BLDC Motor?

A **Brushless DC (BLDC)** motor is a synchronous electric motor in which the traditional
mechanical commutator and carbon brushes are replaced by electronic switching. The rotor
carries permanent magnets; the stator carries the windings. Current direction through the
windings is controlled by a driver (in our case the DRV8311) rather than physical contact.

The result:
- No brush wear → very long service life
- No brush sparking → safe in flammable environments
- Higher efficiency (no brush resistance drop)
- Better heat dissipation (windings on the outside stator)
- Higher speed capability

The trade-off: you need position feedback to know which windings to energize at any given
moment. In the RollerCAN this is provided by the TLI5012BE1000 magnetic encoder.

---

## 1.2 Stator Structure

The stator of a BLDC motor consists of a laminated iron core with copper windings embedded in
slots. For a three-phase BLDC:

```
Phase A: coils connected in series (or parallel) around the stator
Phase B: same, shifted 120° mechanically
Phase C: same, shifted 240° mechanically
```

When current flows through a phase coil it creates a magnetic flux along the coil axis.
By controlling which phases carry current and in what direction, the driver steers the net
magnetic field vector to any arbitrary angle in the plane of rotation.

**Key fact:** For FOC to work, the stator flux vector must be maintained at 90° to the rotor
flux vector. This is the condition for maximum torque per ampere (just like a DC motor where
the brushes ensure the armature current is always 90° to the field).

### Slot and Pole Configuration

The D3504 motor used in RollerCAN has 7 pole pairs (14 poles total) and a 12-slot stator.
This is a common "12N14P" configuration for compact, high-torque outrunners.

- **Poles:** number of magnetic north/south regions on the rotor = 14
- **Pole pairs (p):** = 7
- **Electrical angle per mechanical revolution:** 7 × 360° = 2520°
  (the electrical cycle repeats 7 times per mechanical revolution)

This relationship is critical for FOC: the firmware must track the *electrical* angle, not
just the mechanical angle.

```
electrical_angle = mechanical_angle × pole_pairs
```

In `motordriver.c`, this appears as:
```c
eangle_get = (((((uint16_t)angle_corrected) * 360 * 7 * 7) / 16383) / 7) % 360;
```
The 7×7/7 simplifies to ×7 — multiplying mechanical angle by 7 pole pairs.

---

## 1.3 Rotor Structure

The rotor carries permanent magnets (typically NdFeB — neodymium iron boron — for high energy
density). In an outrunner motor like the D3504, the rotor is the *outer* shell that spins,
and the stator is the fixed inner core. This gives a larger moment arm for the magnets,
increasing torque at a given volume.

The rotor creates a static magnetic field fixed to its physical position. As the rotor turns,
this field direction changes relative to the stator. The stator driver must keep its own
generated field rotating ahead of the rotor field to produce continuous torque.

---

## 1.4 Back-EMF (BEMF)

When the rotor spins, its permanent magnets sweep past the stator windings and induce a
voltage opposing the applied voltage. This is **back-electromotive force (back-EMF)**.

```
BEMF = Ke × ω
```

Where:
- `Ke` is the back-EMF constant (V·s/rad or V/(rpm))
- `ω` is the angular velocity in rad/s

Back-EMF is directly proportional to speed. At high speeds, BEMF reduces the effective
voltage available to push current through the windings. When BEMF ≈ supply voltage, no more
current can flow, and the motor reaches no-load speed. This is the basis of the KV rating.

### Back-EMF Waveform Shape

- **Trapezoidal BEMF:** flat-top waveform, optimal for 6-step (trapezoidal) commutation
- **Sinusoidal BEMF:** sinusoidal waveform, optimal for FOC (sinusoidal current drive)

Most modern high-quality BLDC motors (including the D3504) have nearly sinusoidal BEMF, which
makes FOC the preferred control method.

> ⚠️ **Gotcha:** If you apply sinusoidal currents to a motor with trapezoidal BEMF (or vice
> versa), you get torque ripple at 6× the electrical frequency. Always match the control
> method to the motor's BEMF shape.

---

## 1.5 Torque Generation

Torque in an electric motor arises from the Lorentz force on current-carrying conductors in a
magnetic field:

```
F = I × L × B × sin(θ)
```

Where:
- `I` = current in conductor
- `L` = length of conductor in the field
- `B` = magnetic flux density
- `θ` = angle between current direction and field direction

For maximum force (torque), `θ = 90°`. This is exactly what FOC achieves by maintaining the
stator current vector perpendicular to the rotor flux vector.

### Torque Equation

```
T = (3/2) × p × λ_pm × Iq
```

Where:
- `p` = pole pairs = 7 for D3504
- `λ_pm` = permanent magnet flux linkage (a motor constant)
- `Iq` = quadrature current (the torque-producing component in FOC)

**Key insight:** In FOC, torque is controlled directly by `Iq`. Setting `Id = 0` (no d-axis
current) means all current goes to torque production — no wasted current creating flux
orthogonal to the torque direction. This is why FOC is more efficient than other methods.

---

## 1.6 KV Rating

KV (rpm/V) is the **no-load speed constant** of a BLDC motor. It tells you how fast the motor
spins per volt of applied voltage when unloaded.

```
KV = RPM_no_load / V_applied
```

For the D3504 200KV motor:

```
At 12V:  no-load speed ≈ 12 × 200 = 2400 RPM
At 16V:  no-load speed ≈ 16 × 200 = 3200 RPM
```

### KV ↔ Ke Relationship

KV and the back-EMF constant Ke are inverses (with unit conversion):

```
Ke (V/krpm) = 1000 / KV
Ke (V·s/rad) = 60 / (2π × KV)
```

For 200KV:
```
Ke = 60 / (2π × 200) ≈ 0.0477 V·s/rad
```

### KV and Torque Constant Kt

By the law of energy conservation in an ideal motor:

```
Kt (N·m/A) = 1 / (KV × 2π/60)
           = 60 / (2π × KV)
           ≈ Ke (in SI units)
```

For 200KV:
```
Kt ≈ 0.0477 N·m/A
```

This means: to produce 0.1 N·m of torque, you need approximately 2.1 A of Iq.

> ⚠️ **Gotcha:** KV is measured at no-load. Under load, inductance and resistance drop
> reduce efficiency. The actual operating speed at a given load will be lower than KV × V.

### Why 200KV?

- Low KV (e.g., 50KV) → high torque per amp, low speed → direct-drive robot joints
- High KV (e.g., 2000KV) → low torque per amp, high speed → drone propellers
- 200KV is a mid-range choice: usable for both moderate-speed rotation and position control
  with a reduction gear

The RollerCAN's D3504 at 12V supply gives roughly 2400 RPM no-load, which corresponds to
40 rev/sec or 251 rad/s.

---

## 1.7 Commutation

To keep the motor spinning, the current in each stator winding must be switched as the rotor
rotates. This is called **commutation**. There are two main strategies:

### 6-Step (Trapezoidal) Commutation

The drive switches between 6 discrete states per electrical cycle. In each state, only two
phases are energized. This creates a rotating magnetic field that steps in 60° electrical
increments.

```
State 1: +A, -B
State 2: +A, -C
State 3: +B, -C
State 4: +B, -A
State 5: +C, -A
State 6: +C, -B
```

**Advantages:** Simple, works with hall-sensor position feedback (3 bits of position info).
**Disadvantages:** Torque ripple at 6× electrical frequency, audible noise, lower efficiency.

### FOC (Sinusoidal) Commutation

All three phases carry sinusoidal currents at 120° phase offset, and the amplitude/phase of
those currents is continuously updated based on the rotor position. The result is a
continuously rotating stator field — no 60° steps.

**Advantages:** Smooth torque, quiet operation, maximum efficiency, full torque at any speed.
**Disadvantages:** Requires a high-resolution encoder (the TLI5012B gives 14-bit resolution),
requires more computation (Clarke/Park transforms, SVPWM), higher-quality ADC for current
sensing.

The RollerCAN uses FOC exclusively.

---

## 1.8 Comparison: BLDC vs Brushed DC

| Property | Brushed DC | BLDC |
|----------|-----------|------|
| Commutation | Mechanical (brushes) | Electronic (driver) |
| Lifespan | Limited by brush wear | Very long |
| Efficiency | 75–80% | 85–95% |
| Speed/torque response | Moderate | Fast |
| Complexity | Simple | Requires encoder + driver |
| Cost | Low | Higher |
| Noise (EMI) | High (brush sparking) | Low |
| Heat dissipation | Rotor (hard to cool) | Stator (easy to cool) |
| Control modes | Voltage control only | Current, speed, position |

For the RollerCAN use case (precision robotic joint, continuous rotation), BLDC + FOC is the
clear winner despite higher complexity.

---

## 1.9 Three-Phase Power and Neutral Point

The stator windings are typically connected in a **star (Y) configuration**, with a common
neutral point. The three phase voltages are:

```
Va(t) = V × cos(θe)
Vb(t) = V × cos(θe - 2π/3)
Vc(t) = V × cos(θe + 2π/3)
```

Where `θe` is the electrical angle. The sum `Va + Vb + Vc = 0` at all times (for balanced
three-phase). The driver doesn't need to connect to the neutral — it just applies voltages to
the three terminals.

In the RollerCAN, the DRV8311 generates these three voltages via PWM. The "voltages" are
actually duty cycles on a PWM carrier, and the RollerCAN's Space Vector Modulation generates
the duty cycle values for TIM1 CH1/CH2/CH3.

---

## 1.10 Summary

| Concept | Key Number / Formula |
|---------|---------------------|
| Pole pairs (D3504) | 7 |
| KV rating | 200 RPM/V |
| No-load speed @ 12V | ~2400 RPM |
| Torque constant Kt | ~0.0477 N·m/A |
| Electrical cycles per mechanical rev | 7 |
| BEMF waveform | Near-sinusoidal → use FOC |
| Max efficiency | ~90% (typical for this class) |
| Encoder resolution | 16384 counts/rev (14-bit) |

The next chapter derives the FOC mathematics that allows the firmware to command any arbitrary
torque and direction with precision.
