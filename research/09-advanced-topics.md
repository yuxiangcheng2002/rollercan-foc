# Chapter 09 — Advanced Topics

## 9.1 Field Weakening for High-Speed Operation

In standard FOC, the d-axis current (`id`) is maintained at 0 to maximize torque per ampere. However, as the motor spins faster, the back-EMF increases. When the back-EMF amplitude approaches the DC bus voltage, the inverter can no longer force current into the motor. This point is called the **base speed**.

To operate above base speed, we can inject a **negative d-axis current** (`id < 0`).

### How It Works

The stator creates a magnetic flux vector that opposes the permanent magnet's flux. This reduces the total magnetic flux linking the stator windings, which proportionally reduces the back-EMF. With lower back-EMF, the inverter has enough voltage margin to push `iq` (torque-producing current) into the windings, allowing the motor to spin faster.

### Implementation Considerations

The RollerCAN firmware currently regulates `id = 0`:

```c
// motordriver.c
float32_t id_curr_pi_target = 0;
```

To implement field weakening, you can map the speed error (or voltage saturation margin) to `id_curr_pi_target`. A simple approach:
1. Monitor `ud² + uq²` (the required voltage vector magnitude).
2. If it exceeds 95% of the `Vbus` limit, begin decreasing `id_target` proportionally.
3. Clamp `id_target` to a safe negative value (e.g., -500 mA) to prevent demagnetization.

> ⚠️ **Gotcha:** Field weakening significantly increases total phase current (`Itotal = sqrt(id² + iq²)`), generating more heat in the stator for less torque. The DRV8311 and motor thermal limits must be respected.

---

## 9.2 Cogging Torque Compensation

**Cogging torque** is the jerky, notched feeling you get when turning an unpowered BLDC motor by hand. It's caused by the magnetic attraction between the rotor magnets and the stator iron teeth.

The D3504 (12N14P configuration) has relatively low cogging torque, but in precision haptic applications (like SmartKnob) or slow-moving robotics, even small cogging is noticeable.

### Anti-Cogging Strategy

You can cancel cogging torque by injecting a position-dependent feedforward current:

1. **Calibration:** Spin the motor slowly in current mode (closed-loop speed). Record the required `iq` at every electrical degree (0–360°).
2. **Table Generation:** Average the `iq` values to create a look-up table (LUT) of cogging torque vs. electrical angle.
3. **Injection:** In `Loop_FOC()`, add the LUT value to the current command:
   ```c
   // Anti-cogging injection
   float anti_cogging_iq = cogging_lut[eAngle_360];
   iq_curr_pi_target = commanded_iq + anti_cogging_iq;
   ```

Because RollerCAN has a 14-bit encoder and plenty of flash, storing a 360-entry or even 1024-entry LUT is trivial.

---

## 9.3 Thermal Management

The RollerCAN is densely packaged, meaning thermal dissipation is the primary bottleneck for continuous torque.

### Hardware Limits

- **DRV8311:** Has integrated Thermal Shutdown (TSD) at ~160°C.
- **Motor windings:** Enamel insulation typically degrades >130°C.
- **Continuous Current:** Rated for 0.5 A.
- **Burst Current:** Rated for 1.0 A.

### Firmware Protection

The firmware measures the internal MCU temperature (via ADC1 channel 16) and calculates `temp_lpf`. However, there is no active thermal throttling implemented by default.

To make the system robust for continuous industrial use:

```c
// Example active thermal management in Loop_Control()
if (internal_temp > 80) {
    // Derate max current linearly from 100% at 80°C to 0% at 100°C
    float derate_factor = (100.0f - internal_temp) / 20.0f;
    if (derate_factor < 0.0f) derate_factor = 0.0f;
    
    max_speed_current = default_max_speed_current * derate_factor;
    max_pos_current   = default_max_pos_current * derate_factor;
}
```

---

## 9.4 Slip Ring Electrical Considerations

The RollerCAN module is designed for continuous rotation and often interfaces via slip rings to provide power and communication to downstream devices.

### Communication Reliability

Slip rings introduce momentary contact discontinuities and electrical noise (brush bounce).
- **I2C:** Extremely vulnerable. A missing clock edge or injected noise spike can desynchronize the bus or lock up the state machine. The firmware includes an `i2c_timeout_counter` watchdog that resets the I2C peripheral if it hangs, but packet loss is inevitable.
- **CAN Bus:** Highly recommended for slip rings. FDCAN uses differential signaling (resilient to common-mode noise) and has built-in hardware CRC, ACK, and automatic retransmission.

### Power Filtering

Slip ring bounce causes micro-interruptions in `Vbus`. The RollerCAN includes input capacitance, but if running multiple daisy-chained units, the voltage transients can trigger the firmware OVP (Over-Voltage Protection).

```c
// OVP threshold in mysys.c
if (vol_lpf > 1800) {  // ~18V
    over_vol_flag = 1;
    // ...
}
```
If using a slip ring, consider increasing the low-pass filter time constant for `vol_lpf` or adding hardware TVS diodes.

---

## 9.5 Multi-Motor CAN Bus Topology

Because the RollerCAN supports standard FDCAN, chaining multiple motors is straightforward.

### Addressing

- Node IDs: 0 to 254 (configurable via CAN CMD 7 or I2C reg 0x10).
- Broadcast ID: `0xFE` (254). Any command sent to 0xFE is processed by all nodes.
- Maximum nodes: Limited by the CAN transceiver drive capability (typically 32–110 nodes depending on bus length and termination).

### Synchronization

To start multiple joints simultaneously (e.g., a robot arm):
1. Send position setpoints to each node individually (CMD 18, func `0x7016`). The motors won't move if they are in `SYS_STANDBY`.
2. Send a broadcast Motor ON command (CMD 3 to node `0xFE`).
3. All motors activate and begin tracking their respective setpoints synchronously.

### Termination

The CAN bus requires 120Ω termination resistors at both physical ends of the bus. The RollerCAN module does not include an onboard termination resistor by default, so you must add them externally to the wiring harness.

---

## 9.6 Encoder Calibration Deep Dive

For FOC to work, the firmware must know the exact alignment between the encoder's 0° mark and the motor's electrical 0° (Phase A aligned with the rotor's d-axis).

### Calibration Routine

Triggered by writing `0x01` to I2C register `0xF1`:

1. **Forced Alignment:**
   ```c
   // motordriver.c (case 1)
   eAngle_360 = 0;
   iq_curr_pi_target = 1200.0f;
   ```
   This injects a fixed DC current vector. The rotor magnetically locks to electrical 0°.

2. **Wait for Settling:**
   The firmware waits 28,000 FOC loop cycles (~7 seconds) for mechanical oscillations to damp out.

3. **Record Offset:**
   ```c
   motor_driver_cal_encoder_offset = (uint16_t)angle_get;
   ```

4. **Commit to Flash:**
   Write `0x01` to I2C register `0xF2` to save the offset to flash.

> ⚠️ **Gotcha:** Calibration must be done **unloaded**. If a heavy load or friction prevents the rotor from perfectly aligning with the magnetic field, the offset will be wrong, resulting in poor efficiency, overheating, and reduced max torque. If you replace the encoder magnet or flash a completely blank board, you must run this procedure.
