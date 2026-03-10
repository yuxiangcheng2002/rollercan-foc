# Chapter 12 — Speed Reducers for Direct-Drive Hand Interaction

This chapter covers torque amplification strategies for wearable/hand-mounted haptic devices
based on RollerCAN. The core problem: the D3504 motor's maximum continuous torque (~0.033 N·m)
and burst torque (~0.065 N·m at 1A peak) are too weak for meaningful hand haptics without a
reduction stage. We need to pick a reducer that amplifies torque while preserving the
backdrivability and low inertia required for realistic haptic feedback.

---

## 12.1 Why Direct Drive Isn't Enough

### 12.1.1 RollerCAN Torque Numbers

From the D3504 200KV specification and RollerCAN current limits:

```
Kt (motor torque constant) = 1 / (Kv × 2π/60)
                           = 1 / (200 × 0.10472)
                           ≈ 0.0477 N·m/A

Continuous torque (Ic = 0.5A):  τ_cont = 0.5A × 0.0477 = 0.024 N·m
Burst torque      (Ip = 1.0A):  τ_burst = 1.0A × 0.0477 = 0.048 N·m
Absolute max torque at 1.37A:   τ_max  ≈ 0.065 N·m  (DRV8311 OCP threshold)
```

**Note on motor specifics:** The D3504 at 200KV is typically rated at ~100W at 4S (14.8V),
with a no-load current of ~0.3A. The RollerCAN limits current to 1A burst; the motor itself
could sustain more, but the gate driver and thermal limits cap it here.

### 12.1.2 What Force Feels Like at a Fingertip

Force at a fingertip or palm depends on the lever arm between the actuator output shaft and
the contact point:

```
F = τ / r

where r = lever arm radius (meters)
```

For a typical knob or finger exoskeleton link, r ≈ 20–40 mm. At r = 30 mm:

```
F_direct_drive (burst) = 0.065 N·m / 0.030 m = 2.17 N
F_direct_drive (cont.)  = 0.024 N·m / 0.030 m = 0.80 N
```

**2.17 N** (≈ 220 gf) at a fingertip is marginal. A firm handshake generates ~10–100 N;
a clear button press generates ~3–10 N. For subtle detents and nudges, 2.17 N is just
barely enough — but it saturates immediately, leaving no dynamic range for strong haptic
events.

**For convincing haptics, target 0.5–2.0 N·m at the output shaft** (corresponding to
17–67 N at 30 mm lever). This requires **7×–30× amplification** over bare motor output.

---

## 12.2 Target Specifications for the Reduction Stage

| Parameter | Target | Rationale |
|-----------|--------|-----------|
| Output torque (continuous) | ≥ 0.25 N·m | ~8N at 30mm lever, clear haptic force |
| Output torque (burst) | 0.5–2.0 N·m | Strong click stops, resistance simulation |
| Reduction ratio | 5:1 – 15:1 | Higher ratios = more torque, more inertia |
| Backdrivability | Required | User must push against motor freely |
| Backlash | < 0.5° | Detent resolution compromised above this |
| Axial depth added | < 30 mm | Total assembly < 70 mm axial |
| Diameter increase | < 20 mm | Stay within 60 mm OD for wrist-mounted |
| Reflected inertia | Minimize | Stiff haptic feel degrades with high J_reflected |
| Cost | < $150 | Feasible for research/prototyping |

---

## 12.3 Four Reducer Types in Depth

### 12.3.1 Planetary Gearbox

**Working principle:** Three or more planet gears orbit between a central sun gear (input)
and a fixed ring gear. Output is taken from the planet carrier. The ratio is determined by:
```
R = 1 + (N_ring / N_sun)
```
where N_ring and N_sun are tooth counts. Common ratios: 3:1 to 10:1 per stage; compound
(two stages) can reach 25:1–100:1.

**Compact and high-efficiency:** Planetary gearboxes are the most space-efficient gear type
for moderate ratios. Efficiency is ~94–97% per stage due to multiple gear pairs sharing load.

**Off-the-shelf options for 22–40 mm motors:**
- **Maxon GP 22 series** (22 mm dia): ratios 4:1 to 246:1, very low backlash (<0.5°), $200–500
- **Faulhaber 22/2 series**: similar spec, medical-grade
- **Generic Chinese gearboxes** (AliExpress, Pololu): 25:1–50:1, backlash ~1–3°, $15–40
- **Nema 17 planetary** (42 mm dia, fits over RollerCAN shaft): 5:1 or 10:1, ~$30

**Backlash:** Even quality planetary stages have 0.1–0.5° backlash. At N=24 detents, each
detent is 15° — backlash is a small fraction. But at N=100 detents (3.6° per detent), 0.5°
backlash represents 14% of a detent pitch — noticeable as "fuzziness" at detent edges.

**Backdrivability:** At ratios ≤ 10:1, most planetary gearboxes are backdriveable (friction
angle < 90°). At 25:1+, some are not. Verify with the vendor.

**Reflected inertia:** `J_load_reflected = J_motor × N²`. For N=5:
`J_reflected = J_motor × 25` — the effective inertia the user feels is 25× the motor rotor's
inertia. The D3504 rotor inertia is approximately 5–10 g·cm² → reflected J ≈ 125–250 g·cm².
This feels like a noticeably heavy knob.

**Pros for haptics:**
- Available off-shelf, easy to source
- Moderate ratios (5:1, 10:1) are backdriveable
- High efficiency preserves torque

**Cons for haptics:**
- Backlash degrades detent precision at high N
- Adds 15–25 mm diameter around the motor
- Reflected inertia reduces haptic transparency

---

### 12.3.2 Cycloidal Drive

**Working principle:** A cycloidal disk with N_lobe lobes is driven eccentrically by the
input shaft. As the disk rotates, its lobes engage with N_pin stationary pins on the ring.
Because N_pin = N_lobe + 1, each full input rotation advances the disk by exactly 1 lobe
position, giving reduction ratio:

```
R = N_pin = N_lobe + 1
```

For example, a disk with 11 lobes and 12 pins gives 12:1 reduction.

The output is taken from pins through holes in the cycloidal disk — the eccentric wobble is
cancelled, and only the slow rotation is transmitted to the output.

**Key characteristics:**
- **Ratios:** 6:1 to 100:1 in a single stage (add a second stage for up to ~10,000:1)
- **Backlash:** Near-zero — multiple lobes are always in contact simultaneously (typically
  10–20% of all lobes engage at any time), so compliance is distributed and backlash is
  negligible (<0.1°)
- **Shock resistance:** Excellent — load is distributed across many contact points
- **Axial depth:** Adds only 5–15 mm axially at the same outer diameter as the motor
- **Backdrivability:** At ratios ≤ 20:1, cycloidal drives are backdriveable; at higher ratios
  internal friction makes back-driving difficult but not impossible
- **Efficiency:** ~85–95%, comparable to planetary at low ratios; decreases at high ratios

**DIY cycloidal designs** are widely available on Printables and GrabCAD. A 3D-printed version
at 8:1–12:1 ratio sized for the RollerCAN shaft (5 mm or 8 mm) can be printed in resin or
PETG and is functional for light haptic loads (<0.5 N·m output).

**Pros for haptics:**
- Near-zero backlash — excellent detent precision
- Same outer diameter as motor — doesn't widen the assembly
- Low-ratio versions (8:1–12:1) are backdriveable
- High shock tolerance for abrupt snaps

**Cons for haptics:**
- Custom design/manufacturing required (no common off-shelf options at 40 mm scale)
- Eccentric motion generates some vibration (counterbalance needed for smooth feel)
- Efficiency drops at very high ratios (>30:1)

---

### 12.3.3 Harmonic Drive (Strain Wave Gear)

**Working principle:** A flexible spline (flexspline) with N_f teeth is elastically deformed
by a wave generator (elliptical cam, input shaft) to engage with a rigid circular spline with
N_c = N_f + 2 teeth. Each full rotation of the wave generator advances the flexspline by
exactly 2 teeth, giving:

```
R = N_f / 2
```

A flexspline with 200 teeth gives 100:1 reduction.

**Key characteristics:**
- **Ratios:** 50:1 to 160:1 (standard), up to 320:1 specialty
- **Backlash:** Zero — continuous elastic meshing eliminates all backlash
- **Compactness:** Extremely compact for high ratios — a 30:1 or 100:1 harmonic drive can be
  thinner than a 5:1 planetary
- **Inertia:** Very low — the flexspline is thin-walled sheet metal

**Critical limitation for haptics — NOT backdriveable at typical ratios:**
At ratios ≥ 50:1, the mechanical advantage of the user pushing back on the output is
insufficient to overcome the internal friction of the wave generator. If you push against the
output shaft of a 100:1 harmonic drive, it does not rotate — it locks up. This **breaks the
haptic illusion entirely**. The user cannot physically interact with the motor; they are simply
pushing against a locked mechanism.

At ratios of 30:1 or below, some harmonic drives are marginally backdriveable, but this is
near the bottom of their intended operating range and efficiency is poor.

**When to use harmonic drives:** Robotic arm joints where the user is NOT expected to
backdrrive — the robot holds a pose while external loads act on it. Totally wrong for
interactive haptics.

**When to avoid:** Any application where the human needs to physically push/turn the output
against the motor. That is the definition of haptic interaction. **Avoid harmonic drives for
hand haptics.**

**Pros:**
- Zero backlash
- Extremely high ratios in tiny package
- Well-characterized commercially (Harmonic Drive LLC)

**Cons for haptics:**
- Not backdriveable at useful ratios — fatal for haptic applications
- Expensive ($200–2000 for quality units)
- Flexspline fatigue life limited under cyclic haptic loading

---

### 12.3.4 Capstan Drive (Cable / Tendon Transmission)

**Working principle:** A small-diameter spool (radius r_in) is mounted on the motor shaft.
A cable or Spectra fiber wraps around the spool and transmits tension to a larger-diameter
pulley (radius r_out) on the output. Reduction ratio:

```
R = r_out / r_in
```

For example, r_in = 5 mm, r_out = 30 mm → R = 6:1.

Unlike gears, the cable transmits force only in tension. A pre-tensioning mechanism (spring
or turnbuckle) ensures the cable stays taut in both directions, effectively transmitting
torque bidirectionally.

**Key characteristics:**
- **Ratios:** 5:1 to 20:1 practical range (limited by spool/pulley size, cable wear)
- **Backlash:** Near-zero when properly tensioned — cable stretch is the only compliance
- **Backdrivability:** Excellent — friction in a cable system is extremely low (coefficient
  <0.01 for steel cable on aluminum spool). The backdrive force is essentially just cable
  tension friction, which can be made negligible
- **Added inertia:** Near-zero — the cable has negligible mass; the motor stays stationary
  on the frame. The output pulley's inertia is small (light disk vs. gear teeth)
- **Axial depth:** Adds nothing axially — spool mounts on existing shaft, pulley routes
  wherever needed
- **Diameter:** Spool is small (10–20 mm dia); output pulley integrates into the exoskeleton
  or knob structure

**Used in haptic gloves:** Capstan drives are the dominant choice for wearable haptic devices.
HaptX Gloves, Dexmo, and most academic haptic exoskeleton designs use cable transmissions
specifically for their transparency and backdrivability.

**Cable material choices:**
- **Spectra/Dyneema** (UHMWPE fiber): Extremely strong (250 kg breaking load at 1 mm dia),
  minimal stretch (~1% at working load), self-lubricating, no rust. Best for haptics.
- **Stainless steel cable**: Low stretch, durable, but requires corrosion protection
- **Kevlar**: Good but higher creep under sustained load

**Spool design for RollerCAN:**
The RollerCAN output shaft is likely 5 mm D-shaft or keyed. Mount a 10 mm diameter aluminum
spool. At 5:1 ratio, the output pulley is 50 mm diameter — large enough to integrate directly
into a finger link or wrist structure.

**Pros for haptics:**
- Highest transparency of all reducer types
- Near-zero backlash (cable compliance only)
- Excellent backdrivability — closest to direct drive feel
- No added inertia at motor
- Motor can be located remotely (off-finger, on wrist or forearm)
- 3D-printable spool and pulley designs widely available

**Cons for haptics:**
- Requires precise cable tensioning — too loose = backlash, too tight = friction
- Cable wear and replacement (design for serviceability)
- Routing constraints — cable path must avoid pinch points and have low-friction guides
- Limited ratio range (5:1–20:1) without multi-wrap capstan

---

## 12.4 Comparison Table

| Reducer Type | Ratio Range | Backlash | Backdriveable | Axial Depth Added | OD Change | Approx Cost | Best for Haptics? |
|--------------|-------------|----------|---------------|-------------------|-----------|-------------|-------------------|
| Planetary gearbox | 3:1 – 25:1 (1-stage) | Low–Med (0.1°–3°) | Yes (≤10:1) | +15–25 mm | +10–20 mm | $30–500 | Good |
| Cycloidal drive | 6:1 – 100:1 | Near-zero (<0.1°) | Yes (≤20:1) | +5–15 mm | Minimal | $0 (DIY) – $200 | Excellent |
| Harmonic drive | 50:1 – 160:1 | Zero | ❌ No | +5–15 mm | None | $200–2000 | Poor (not backdriveable) |
| Capstan drive | 5:1 – 20:1 | Near-zero | ✅ Yes (best) | None | None | $5–50 (DIY) | Best |

---

## 12.5 Recommended Path: Capstan or Planetary

### Primary recommendation: Capstan drive at 5:1–10:1

For a wrist-worn or hand-mounted device using RollerCAN:

1. **Mount a 12 mm aluminum spool** on the RollerCAN output shaft.
2. **Wind 1 mm Spectra line** in a multi-layer wrap for high cable capacity.
3. **Route via PTFE-lined conduit** (like Bowden cable) to a 50–100 mm pulley on the
   finger exoskeleton link.
4. **Pre-tension via spring mechanism** on the output pulley axle.

This gives 8:1 ratio (50 mm / 12 mm spool with wraps), zero backlash, full backdrivability,
and the motor stays on the wrist/forearm — far away from the fragile finger joints.

**Why not cycloidal?** A cycloidal drive at 8:1 would work, but it requires custom
manufacturing and adds eccentric vibration. The capstan is simpler, lower-friction, and
allows motor remote mounting.

**Why not planetary?** A 5:1 planetary with low backlash (Maxon/Faulhaber) is a viable
secondary option if the cable routing is impractical. Choose a stage with <0.5° backlash.

### Secondary recommendation: Low-backlash planetary at 5:1 (if cable routing is impractical)

A Nema-17-sized (42 mm dia) 5:1 planetary stage bolted directly to the RollerCAN face is the
simplest rigid option. Off-shelf availability (many vendors, ~$30–60) and no cable management.
Total assembly: ~80 mm axial, 42 mm diameter — fits on a wrist brace.

---

## 12.6 Size Analysis

RollerCAN module dimensions (approximate, from M5Stack documentation):

```
Motor + PCB + housing: ~40 × 40 × 40 mm cube
Output shaft: 5 mm diameter, 10 mm protrusion
```

**Target total assembly: < 80 mm in any axis** for wrist-worn, < 60 mm for finger-mounted.

| Configuration | Total length | Total width | Wearable? |
|---------------|-------------|-------------|-----------|
| RollerCAN alone | 40 mm | 40 mm | Yes |
| + 5:1 Planetary (inline) | 40 + 35 = 75 mm | 42 mm | Yes (wrist) |
| + 10:1 Planetary (inline) | 40 + 45 = 85 mm | 42 mm | Marginal |
| + Capstan spool only | 40 + 15 = 55 mm | 40 mm | Yes |
| + Cycloidal 8:1 | 40 + 15 = 55 mm | 42 mm | Yes |

The capstan configuration wins on form factor: the spool adds only 15 mm axially, and the
bulk of the mechanism (pulley, exoskeleton link) is distributed along the finger/wrist.

---

## 12.7 Torque Budget — Worked Example

**Scenario:** Single-axis wrist haptic feedback for finger joint, using capstan 8:1.

```
Motor burst torque:           τ_motor = 0.065 N·m  (at 1A, DRV8311 OCP limit)
Capstan ratio:                N = 8
Capstan efficiency:           η ≈ 0.97  (cable on spool, very low friction)

Output torque at pulley:      τ_out = τ_motor × N × η
                                    = 0.065 × 8 × 0.97
                                    = 0.504 N·m  ✅ Exceeds 0.5 N·m target

Force at fingertip (r=30mm):  F = τ_out / r
                                = 0.504 / 0.030
                                = 16.8 N  ≈ 1.7 kg — strong, perceptible finger resistance

Continuous torque output:     τ_cont = 0.024 × 8 × 0.97 = 0.186 N·m  ≈ 6.2N at 30mm
```

**Comparison at 5:1 planetary (η = 0.95, backlash 0.3°):**

```
τ_out = 0.065 × 5 × 0.95 = 0.309 N·m
F     = 0.309 / 0.030     = 10.3 N  ≈ 1.05 kg — good haptic force
```

Both options exceed the 0.5 N·m minimum. The capstan at 8:1 provides more force headroom
while maintaining better backdrivability.

**Detent feel at output:** With A = 0.03 N·m detent amplitude at the motor:
```
τ_detent_output = 0.03 × 8 × 0.97 = 0.233 N·m = 7.8 N at 30mm lever
```
This is a very firm, distinct click. Reduce amplitude to A = 0.005 N·m for subtle detents
(1.3 N per click at finger).

---

## 12.8 Backdrivability Requirement

**Why it is non-negotiable for haptics:**

In a haptic device, the human is the input, not just the output. The haptic illusion works
only when:
1. The user moves the joint (backdrives the motor), and
2. The motor responds by commanding a force that the user feels as a virtual feature.

If the motor cannot be backdriven, steps 1 never happens — the user pushes against a locked
mechanism that feels like a rigid stop, not a virtual feature. The haptic feedback is entirely
destroyed.

**Backdrive force test for a reducer:**
```
τ_backdrive_required = τ_motor × η_backdrive × N
```
For the user to backdrive, the required input force must be less than what the user can
comfortably provide (< 5 N at fingertip = 0.15 N·m at the output for a 30mm lever).

A 5:1 planetary with η_backdrive = 0.9:
```
τ_user_required = 0.15 N·m / (5 × 0.9) = 0.033 N·m at motor shaft
```
The motor's rotor friction + back-EMF load at this torque is small → backdriveable.

A 100:1 harmonic drive with η_backdrive = 0.3 (typical for harmonic):
```
τ_user_required = 0.15 / (100 × 0.3) = 0.005 N·m at motor shaft
```
The motor's detent + cogging torque alone (~0.003–0.010 N·m) can match or exceed this →
**the drive may self-lock** under light user force → non-backdriveable in practice.

**Rule:** Keep reduction ratio × (1/η_backdrive) < 20 for reliable backdrivability.
Capstan at 8:1 with η=0.97: product = 8.2 → excellent.
Planetary at 10:1 with η=0.90: product = 11.1 → good.
Harmonic at 100:1 with η=0.30: product = 333 → self-locking, unusable for haptics.

---

## 12.9 Reflected Inertia

When a reducer is placed between motor and user, the user perceives an **apparent inertia**
that includes the reflected motor inertia:

```
J_apparent = J_load + N² × J_motor
```

where N is the reduction ratio and J_motor is the rotor inertia.

**For the D3504 motor:** Rotor inertia J_motor ≈ 6 g·cm² (estimated from rotor diameter ~22 mm,
mass ~15 g, assuming solid cylinder: J = 0.5 × m × r² = 0.5 × 0.015 × 0.011² ≈ 9e-7 kg·m²
= 9 g·cm²; use 6 g·cm² as a conservative estimate for a hollow-magnet rotor).

| Ratio N | N² | J_reflected (g·cm²) | Perceived feel |
|---------|----|----------------------|----------------|
| 1 (direct) | 1 | 6 | Very light, transparent |
| 3:1 | 9 | 54 | Slightly heavy |
| 5:1 | 25 | 150 | Noticeably heavy |
| 8:1 | 64 | 384 | Heavy, limits bandwidth |
| 10:1 | 100 | 600 | Sluggish for high-freq haptics |

**Mitigation strategies:**

1. **Choose a low-inertia motor:** Disk/pancake BLDCs with hollow-magnet rotors (e.g.,
   T-Motor, KDE Direct) have J_motor as low as 1–2 g·cm², vs 6–10 g·cm² for cylindrical.
   A 5:1 ratio on a 1 g·cm² motor gives J_reflected = 25 g·cm² — nearly transparent.

2. **Lower the ratio:** 5:1 is a much better tradeoff than 10:1 for haptic transparency.
   Compensate with longer lever arm at the output if more force is needed.

3. **Torque ripple cancellation:** High N² makes cogging torque felt at output = N × τ_cogging.
   Anti-cogging LUT (Chapter 09) is even more important at high reduction ratios.

4. **Active inertia compensation:** Add a feedforward term proportional to angular acceleration
   to cancel the reflected inertia in the current command:
   ```c
   float iq_inertia_comp = -(J_motor * N * N / KT_MOTOR) * angular_accel;
   iq_curr_pi_target += (int32_t)(iq_inertia_comp * 1000.0f);
   ```
   This requires an angular acceleration estimate — differentiate the encoder velocity signal
   with a low-pass filter.

---

## 12.10 3D-Printable Options

### Cycloidal reducers

High-quality parametric cycloidal drive designs for small motors:
- **"Mini Cycloidal Drive" by ProtoHaven** (Printables.com): 8.5:1, ~40 mm diameter, fits
  a 22 mm motor. Print in resin for precision lobes.
- **"Cycloidal Gearbox" by Gear Down For What** (Printables): configurable ratio, includes
  anti-backlash preload pin.
- **GrabCAD "Cycloidal Speed Reducer"**: FreeCAD parametric, allows custom lobe count.

For RollerCAN: design a 10:1 cycloidal to fit over the existing motor can, with the output
flange matching the RollerCAN mounting holes (M3 or M4 pattern).

### Capstan spools and pulleys

- **Spectra line spool** for 5 mm shaft: simple turned aluminum or 3D-printed PLA+. A 12 mm
  diameter × 15 mm long spool with a 1 mm groove pitch holds 10+ wraps of 0.5 mm Spectra.
- **Finger exoskeleton link with integrated pulley** (GrabCAD "OpenHand" project): parametric
  designs include capstan pulleys at standard sizes.
- **RollerCAN capstan mount**: 3D print a bracket that clamps around the RollerCAN housing,
  positions the spool on the output shaft, and provides a cable exit guide tube.

### Integration sketch: Capstan on RollerCAN

```
[RollerCAN module]──[Output shaft 5mm]──[Capstan spool Ø12mm]
                                               │
                                    [Spectra cable, 0.5mm]
                                               │
                              [PTFE Bowden conduit (70mm)]
                                               │
                              [Finger exoskeleton link]
                              [Output pulley Ø50mm, 8:1 ratio]
                              [Knuckle joint with bearing]
```

The RollerCAN mounts on a wrist strap or palm dorsal plate. The cable runs over the back of
the hand through PTFE tubing to a small pulley on the proximal phalanx. Rotating or
flexing the finger back-drives the motor shaft through the cable; the motor commands torque
to simulate detents or resistance.

---

## 12.11 Integration Considerations for RollerCAN

### Firmware changes needed for torque-mode operation with reducer

When using a reducer, position/velocity readings at the motor shaft must be scaled to output:

```c
// In mysys.c — add gear ratio compensation
#define GEAR_RATIO 8.0f  // Capstan or planetary ratio

// Output shaft position:
float output_position_deg = motor_position_deg / GEAR_RATIO;

// For detent engine (Chapter 11), use output position:
float theta_output = g_position / GEAR_RATIO;  // in radians at output
```

**Current limit must be respected at the motor level** — the reducer amplifies torque but
the motor and DRV8311 still see the same current. The 1A burst limit applies regardless of
reducer type.

### Cable tensioning feedback (capstan)

To detect cable slack (loss of tension → backlash), add a current monitoring check:
if `|iq_curr_pi_target|` is nonzero but `velocity` doesn't respond, cable may be slack. Log
and alarm via CAN feedback frame.

### Encoder on output shaft (optional but recommended)

For high-precision haptics with a reducer, add a second magnetic encoder on the **output
shaft** (not the motor shaft). This eliminates backlash and cable stretch from the control
loop. A second TLI5012BE on the output shaft, read via a separate SPI CS line, provides
direct output position feedback. The firmware then runs the haptic engine on output position,
not inferred output position.

---

## Summary

- The RollerCAN's bare torque (0.065 N·m burst) provides ~2.2 N at a 30 mm fingertip lever —
  marginal for haptics. A 5:1–10:1 reduction stage achieves the 0.5–2.0 N·m target.
- **Capstan (cable) drive** is the best choice for wearable hand haptics: backdriveable,
  near-zero backlash, no added inertia, motor stays on the wrist.
- **Cycloidal drive** is best if cable routing is impractical: near-zero backlash, same OD as
  motor, good backdrivability at ≤ 12:1.
- **Planetary gearbox** (5:1, low-backlash) is the off-shelf fallback if custom mechanics are
  unavailable.
- **Harmonic drive must be avoided** — not backdriveable at useful ratios, breaks haptic feel.
- Reflected inertia `J = N² × J_motor` grows quadratically; keep N ≤ 8 and choose
  low-inertia motors (pancake BLDCs) to minimize it.
- At 8:1 capstan: τ_output = 0.504 N·m burst, 16.8 N at 30 mm lever — strong, clear haptics.
- Scale encoder position and haptic engine by gear ratio in firmware. Anti-cogging becomes
  more important at higher ratios.
