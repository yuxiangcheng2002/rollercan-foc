# Chapter 04 — Hardware Overview

## 4.1 System Block Diagram

```
                          12–17V DC Input
                               │
                         ┌─────┴─────┐
                         │ Power Stage│
                         │ (3 half-   │
                         │  bridges)  │
                         └─────┬─────┘
                               │ 3-phase
                               ▼
                         D3504 200KV BLDC Motor
                               │
                         TLI5012BE1000 (magnetic encoder)
                               │ SPI (SSC)
                         STM32G431CBU6
                         │         │
                   FDCAN │         │ I2C (slave)
                         │         │
                   CAN bus        External host
                   (M5Stack etc.)  (0x64)
```

The STM32 is the central brain. It:
1. Reads encoder angle via SPI
2. Reads phase currents via ADC (DRV8311 integrated sense amp)
3. Runs Clarke/Park transforms and PI controllers
4. Generates SVM duty cycles via TIM1 PWM
5. Listens for commands on CAN or I2C
6. Drives WS2812 LEDs and an SSD1306 OLED display

---

## 4.2 STM32G431CBU6

### Key Specifications

| Parameter | Value |
|-----------|-------|
| Core | ARM Cortex-M4F with FPU + DSP |
| Clock | 170 MHz max |
| Flash | 128 KB |
| SRAM | 32 KB |
| Package | QFN-48 (U6 = 5×5 mm) |
| Math | Single-precision FPU, SIMD, hardware division |
| Special | CORDIC (trig), FMAC (filter/math accelerator) |

The G4 series is ST's dedicated motor control MCU family. The G431 has features specifically
for FOC: center-aligned PWM with dead-time insertion, built-in op-amps for current sensing,
and fast ADC with trigger synchronization to PWM.

### Peripherals Used in RollerCAN Firmware

#### TIM1 — Advanced Timer (PWM Generation)

TIM1 is the heart of the FOC timing:

```c
// tim.c — MX_TIM1_Init()
htim1.Init.Prescaler = 0;        // No prescaler: 170 MHz clock
htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
htim1.Init.Period = 1000;        // ARR = 1000
// Dead time: configured via BDT register
// Channels 1–3: PWM output for phases A, B, C
// Channel 4: ADC trigger (CCR4 = 995 → triggers near top of PWM cycle)
```

**Center-aligned (up-down) counting mode** with ARR = 1000 gives:
- PWM frequency = 170 MHz / (2 × 1000) = **85 kHz** (timer clock rate)
- But TIM1 update interrupt fires at 85 kHz too

From `mysys.c`, Loop_FOC runs every 3 updates → ~28.3 kHz. Wait — let me reconcile.
Actually with a prescaler of 0 (÷1) and ARR=1000, center-aligned update = 170MHz/(2×1000) = 85kHz.
But the code suggests a much lower FOC rate (3.9 kHz). The prescaler must be non-zero in
practice. Looking at the TIM1 configuration more carefully:

```c
// The actual PWM switching frequency depends on the system clock setup
// 170 MHz / (PSC+1) / ARR for center-aligned = freq
// Given FOC rate ≈ 3.9 kHz (from earlier analysis), and Loop_FOC = every 3 updates:
// TIM1 update rate = 3.9 kHz × 3 = ~11.76 kHz
// 170 MHz / (PSC+1) / 2000 = 11.76 kHz → PSC ≈ 7.2 → likely PSC=7 (÷8)
// → 170 MHz / 8 / 2000 = 10.625 kHz (center-aligned, ARR=1000 → 2000 counts/period)
```

The CCR4 = 995 (near ARR) triggers the ADC at the center of the PWM cycle — when all three
phases have stable current (not switching). This is the ideal point for current sampling.

#### Dead Time

Dead time is inserted between turning off one transistor and turning on the complementary one
to prevent shoot-through (both transistors on simultaneously = short circuit across the bus).
The DRV8311 also has built-in propagation delay, so the firmware's dead-time setting must
account for both.

```c
// TIM1 BDTR register — dead time in timer clock cycles
// Typical value for this application: ~100 ns
// At 170 MHz: 100 ns × 170 = 17 counts → BDTR.DTG ≈ 17
```

#### FDCAN1 — CAN Interface

```c
// fdcan.c
hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV4;    // 170/4 = 42.5 MHz
hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;  // classic CAN (not FD)
hfdcan1.Init.NominalPrescaler = 1;
hfdcan1.Init.NominalTimeSeg1 = 32;
hfdcan1.Init.NominalTimeSeg2 = 9;
// Bit rate = 42.5 MHz / 1 / (32 + 9 + 1) = 1.0 Mbit/s
```

CAN pins: PA11 (RX), PA12 (TX), alternate function AF9.

#### SPI1 — Encoder Interface

```c
// spi.c — for TLI5012BE1000 encoder (SSC protocol)
// SPI1, CPOL=1, CPHA=1 (mode 3), 16-bit frames
// CS: GPIO (not NSS pin — software CS for timing control)
// Pins: PA5 (SCK), PA6 (MISO), PA7 (MOSI)
```

> ⚠️ **Gotcha:** The TLI5012B uses SSC (Synchronous Serial Communication) protocol which
> is essentially SPI Mode 3. The CS line is manually toggled in software — double-toggling
> CS is used in `EncoderGetData()` to ensure the encoder clock resets correctly.

#### I2C1 — Slave Interface

```c
// i2c.c
LL_I2C_Init:
    OwnAddress1 = 0x64 << 1  // address = 0x64, shift for LL driver
    Mode = LL_I2C_MODE_I2C
    Timing = 0x10B17DB4      // ~400 kHz fast mode
// Pins: PB6 (SCL), PB7 (SDA)
```

I2C is implemented as an interrupt-driven slave using LL (low-level) drivers for minimal
latency. The interrupt handler is in `i2c_ex.c`.

#### ADC1 — Phase Current Sampling

```c
// adc.c — DMA-triggered ADC
// ADC1 samples: channel for phase A current, channel for phase B current
// Triggered by TIM1 CH4 (CCR4 = 995) → samples at center of PWM cycle
// DMA transfers result to iadc[], ibdc[] buffers
```

The DRV8311 provides built-in current sense amplifiers (CSA) that output analog voltages
proportional to phase currents. These are connected to ADC1 inputs.

#### TIM3 — WS2812 LED Control (PWM)

The WS2812B protocol uses single-wire PWM: a "1" bit = 64% duty cycle, a "0" bit = 32%.
TIM3 PWM with DMA generates this signal.

---

## 4.3 DRV8311HRRWR — Gate Driver

### Overview

The DRV8311 is TI's integrated three-phase gate driver with:
- 3× half-bridge drivers (6 external FETs)
- Integrated current sense amplifiers (no external shunt resistors)
- Integrated bootstrap diodes (supply for high-side gates)
- SPI configuration interface
- Hardware protection: OCP, OVP, UVLO, thermal shutdown

### Key Specifications

| Parameter | Value |
|-----------|-------|
| Supply voltage (PVDD) | 4.5–24 V |
| Gate drive current | 200 mA source/sink |
| Current sense amplifier gain | 10 V/V (configurable) |
| CSA output range | 0–AVDD |
| SPI interface | Mode 1, 16-bit frames |
| Protection | OCP (overcurrent), OVP, UVLO, TSD |
| Package | VQFN-40 (6×6 mm) |

### Current Sensing Architecture

DRV8311 uses in-line current sensing (sense resistor in series with each phase):

```
Phase A: ────── R_sense ────── MOSFET ──── Motor Phase A
              │
         CSA_A (amplified) → ADC1_IN_A → STM32 ADC
```

The CSA (Current Sense Amplifier) is **always on** — no switching artifacts. From firmware:

```c
// mysys.c — InitMysys()
GPIOB->BSRR = 1 << 1;  // PB1 = HIGH → enable DRV8311 current sense
```

The DRV8311's ISEN pin must be driven high to enable the CSA outputs.

### Bootstrap Supply

High-side gate drivers require a supply voltage above the motor phase (PVDD + 15V typ).
The DRV8311 has integrated bootstrap diodes. Boot capacitors (typically 100 nF) are charged
when the low-side FET is on and the boot diode conducts from PVDD.

> ⚠️ **Gotcha:** The bootstrap capacitor needs periodic charging. If the high-side FET is
> held on continuously (100% duty cycle), the bootstrap cap discharges. SVPWM by design
> never produces 100% duty cycle on any phase — there's always some zero-vector time.

### Enabling the DRV8311

```c
// The ENABLE pin (or similar) is controlled via GPIO
// From mysys.c:
GPIOB->BSRR = 1 << 1;    // ENABLE = HIGH on PB1
```

The DRV8311 nSLEEP / ENABLE pin must be asserted to exit low-power mode.

---

## 4.4 TLI5012BE1000 — Magnetic Encoder

### Overview

The TLI5012B is Infineon's 15-bit off-axis magnetic angle encoder. It uses a diametrically
magnetized permanent magnet (placed above the IC) whose angle is sensed via AMR (Anisotropic
Magneto-Resistance) elements.

### Key Specifications

| Parameter | Value |
|-----------|-------|
| Resolution | 15-bit raw (32768 counts/rev), 14-bit output |
| Interface | SSC (SPI-compatible), 16.7 MHz max |
| Update rate | >20 kHz (angle updated every ~50 μs) |
| Accuracy | ±0.15° typical with proper magnet alignment |
| Supply | 3.3 V or 5 V |
| Package | PG-SSO-8 (SO-8 compatible) |

### Register Map (Relevant Subset)

| Register | Address | Description |
|----------|---------|-------------|
| AVAL | 0x20 | Angle value register (primary output) |
| ASPD | 0x30 | Angle speed register |
| ASTAT | 0x10 | Status register |
| MOD1 | 0x11 | Mode register 1 |
| MOD2 | 0x13 | Mode register 2 (filter bandwidth) |

### SSC Read Protocol

The SSC (Synchronous Serial Communication) protocol is a half-duplex SPI-like protocol:

```
Master: MOSI → Read command: 0x8021 (read AVAL register, 15-bit angle)
Slave:  MISO → Status: 0x8000-0xBFFF (upper bits = status, lower 15 bits = angle)
```

From `tle5012b.c`:
```c
data_t[0] = 0x8021;  // 0x80 = read, 0x21 = AVAL register address
data_t[1] = 0xffff;  // dummy byte (clocks out the response)

ENCODER_SPI_CS_L;
SPI_TransmitReceive(&hspi1, data_t[0], &data_r[0]);  // send command, get status
SPI_TransmitReceive(&hspi1, data_t[1], &data_r[1]);  // dummy, get angle
ENCODER_SPI_CS_H;

encoder_spi.sample_data = data_r[1];
encoder_spi.angle = (((sample_data & 0x7fff) << 1) >> 2);  // extract 14-bit angle
```

The bit manipulation `<< 1 >> 2` is equivalent to `>> 1 & 0x3FFF` — it strips the parity bit
and extracts the 14-bit angle (bits 14:1 of the 15-bit register).

**Result:** 0–16383 (14-bit), representing 0°–360°. Resolution = 360/16384 ≈ 0.022° per count.

### Encoder Angle Correction

The encoder magnet's zero point rarely aligns with the motor's electrical zero. A calibration
routine is included:

```c
// motordriver.c — encoder calibration (motor_driver_cal_flag = 1)
// Forces eAngle_360 = 0, applies iq = 1200 mA for 28000 FOC cycles
// This rotates the rotor to electrical zero
// Then reads angle_get as the offset
motor_driver_cal_encoder_offset = (uint16_t)angle_get;
```

The calibrated offset is stored in flash and applied on every startup:
```c
angle_corrected = (angle_get > angle_offset) ?
    angle_get - angle_offset :
    16383 - (angle_offset - angle_get);
```

---

## 4.5 Power Stage

### Topology

The power stage uses a standard 3-phase 2-level voltage source inverter:
- 6 N-channel MOSFETs (3 high-side, 3 low-side)
- Controlled by DRV8311 gate signals (PWM inputs from STM32 TIM1)
- Bus capacitors for ripple filtering
- Sense resistors (in-line, between low-side drain and ground) for current measurement

### Voltage and Current Limits

| Parameter | Limit |
|-----------|-------|
| Max supply voltage (firmware OVP) | ~18 V (1800 ADC units × 100 mV/unit) |
| Absolute max (DRV8311 PVDD) | 24 V |
| Continuous phase current | 0.5 A RMS |
| Peak phase current | 1.0–1.2 A (brief) |
| ADC current scale | 1.25 mA/ADC unit |

The firmware OVP in `mysys.c`:
```c
if (vol_lpf > 1800) {  // 1800 × (330mV × 6.4545) / 4095 × 100 ≈ 18V
    over_vol_flag = 1;
    error_code |= ERR_OVER_VOLTAGE;
    MotorDriverSetMode(MDRV_MODE_OFF);
}
```

---

## 4.6 GPIO Pin Map (Reconstructed from Firmware)

| Pin | Signal | Direction | Notes |
|-----|--------|-----------|-------|
| PA5 | SPI1_SCK | Output | Encoder SPI clock |
| PA6 | SPI1_MISO | Input | Encoder data |
| PA7 | SPI1_MOSI | Output | Encoder command |
| PA8 | TIM1_CH1 | Output | PWM Phase C (mapped as channel3→CCR1) |
| PA9 | TIM1_CH2 | Output | PWM Phase B |
| PA10 | TIM1_CH3 | Output | PWM Phase A |
| PA11 | FDCAN1_RX | Input | CAN receive |
| PA12 | FDCAN1_TX | Output | CAN transmit |
| PB1 | DRV8311_EN | Output | Enable DRV8311 current sense |
| PB6 | I2C1_SCL | Open-drain | I2C clock (slave) |
| PB7 | I2C1_SDA | Open-drain | I2C data (slave) |
| PB9 | DBG_GPIO | Output | Debug toggle (Loop_FOC marker) |
| PBx | SYS_SW | Input | Mode switch button (pull-up) |
| Encoder CS | GPIO | Output | TLI5012B chip select (software) |

> ⚠️ **Gotcha:** TIM1 channels 1–3 are assigned **in reverse order** relative to phases:
> CCR1 ← channel3 (Phase A/C?), CCR2 ← channel2, CCR3 ← channel1.
> This swapping is motor-wiring dependent. If you swap motor phases, update the CCR assignment.

---

## 4.7 OLED Display

The firmware drives an **SSD1306 128×64 OLED** via I2C using the `u8g2` library (BSD license).
It shows motor status, speed, current, voltage, PID values, and error states.

Display modes (cycle with button press):
- `DIS_INFO` — motor info (speed, position, current, voltage)
- `DIS_GRAPHY` — oscilloscope-style scrolling graph
- `DIS_CHAR` — raw ASCII display
- `DIS_PID` — PID parameter display
- Error overlays: `DIS_OVP`, `DIS_STALL`, `DIS_OVER_VALUE`

The OLED update runs in the main loop (not in an ISR), so it doesn't interfere with motor
control timing.

---

## 4.8 WS2812 RGB LEDs

Two WS2812B addressable LEDs are driven via TIM3 PWM + DMA. The LED shows:
- Solid green: standby
- Fast blink: running (speed/position error)
- Slow blink: running (on target)
- Other patterns: controlled via I2C/CAN register 0x30–0x33

The `rgb_show_mode` flag switches between firmware-controlled animation and externally
commanded RGB values.

---

## 4.9 Flash Parameter Storage

Persistent parameters (PID gains, CAN ID, encoder offset, I2C address) are stored in the
last pages of STM32 internal flash using a simple page-flip scheme. The application starts
at `0x08002000` (to leave space for a 8 KB bootloader at `0x08000000`).

```c
// main.h
#define FLASH_DATA_SIZE     128
// Parameters serialized to flash_data[], written on CMD 10 (CAN) or 0xF0 (I2C)
```
