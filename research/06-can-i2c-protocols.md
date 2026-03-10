# Chapter 06 — CAN & I2C Protocol Reference

This chapter is the definitive protocol reference derived directly from the firmware source.
Use it when building host software to control the RollerCAN.

---

## 6.1 CAN Bus Overview

The RollerCAN uses **classic CAN** (not CAN FD) with **29-bit extended ID** frames.

| Parameter | Value |
|-----------|-------|
| Frame format | Classic CAN |
| ID type | Extended (29-bit) |
| Data length | Always 8 bytes |
| Default baud rate | 1 Mbit/s |
| Supported baud rates | 1 Mbit/s (index 0), 500 kbit/s (index 1), 250 kbit/s (index 2) |
| Default node ID | 168 (0xA8) |

### CAN ID Layout

The 29-bit extended identifier is partitioned as:

```
Bits [28:24] = cmd_id   (5 bits → values 0–31)
Bits [23:16] = cmd_para (8 bits → command parameter / sub-command)
Bits [15:8]  = option   (8 bits → usually host's reply node ID)
Bits [7:0]   = node_id  (8 bits → target device CAN ID)
```

In code:
```c
// fdcan.c
fdcan1_TxHeader.Identifier = ((cmd_id << 24) | (option << 8) | node_id);

// Parsing received frame:
cmd_id   = (rx_header.Identifier >> 24) & 0xFF;
cmd_para = (rx_header.Identifier >> 16) & 0xFF;
option   = (rx_header.Identifier >>  8) & 0xFFFF;
// node_id = rx_header.Identifier & 0xFF;
```

> ⚠️ **Gotcha:** The filter is set to accept only frames with `node_id == can_id` in the
> low byte. To broadcast to all nodes, use node_id = 0xFE. The RollerCAN responds to 0xFE.

### Feedback Frame Format

Most commands return a feedback frame. The feedback always uses `cmd_id = 2` with:

**Identifier:**
```
[cmd_id=2][status:8][node_id:8][requester_option:8]
```

Where the status byte (bits [23:16]) encodes:
```
Bits [7:6] = sys_status  (0=STANDBY, 1=RUNNING, 2=ERROR)
Bits [5:3]  = motor_mode (1=SPEED, 2=POS, 3=CURRENT, 4=DIAL)
Bits [2:0]  = error_code (bit 0=OVP, bit 1=STALLED, bit 2=OVER_VALUE)
```

**Data bytes [0:7]:**
```
[0:1] = RPM       (int16, signed, units: RPM)
[2:3] = Position  (int16, signed, units: degrees, range approximately ±32767°)
[4:5] = Current   (int16, signed, units: mA)
[6:7] = Voltage   (int16, signed, units: 10 mV, so 1200 = 12.00V)
```

---

## 6.2 CAN Command Table

### cmd_id = 0 — Ping
**Bytes:** don't care
**Response:** feedback frame (all zeros data)
**Use:** verify device is alive

```
TX: ID=(0 << 24 | 0 << 8 | 0xA8)  Data=[00,00,00,00,00,00,00,00]
RX: ID=(0 << 24 | 0xA8 << 8 | 0xFE)  Data=[feedback]
```

---

### cmd_id = 2 — Feedback (device → host)
This is the response frame format used for all responses. Not sent by the host.

---

### cmd_id = 3 — Motor ON
**Bytes:** don't care  
**Effect:** Sets `motor_output = 1`, calls `MotorDriverSetMode(MDRV_MODE_RUN)` if no error

---

### cmd_id = 4 — Motor OFF
**Bytes:** don't care  
**Effect:** Sets `motor_output = 0`, calls `MotorDriverSetMode(MDRV_MODE_OFF)`

---

### cmd_id = 7 — Set CAN Node ID
**cmd_para:** new CAN ID (0–254)  
**Effect:** Changes `can_id`, triggers CAN re-init and flash save  
**Response:** Ping response on NEW CAN ID

> ⚠️ **Gotcha:** After sending cmd_id=7, the device responds on the NEW ID. Update your
> host-side filter immediately.

---

### cmd_id = 9 — Clear Error / Remove Stall Protection
**Bytes:** don't care  
**Effect:** Clears `ERR_STALLED`, resets stall counter, transitions back from
`MODE_SPEED_ERR_PROTECT` → `MODE_SPEED` or `MODE_POS_ERR_PROTECT` → `MODE_POS`

---

### cmd_id = 10 — Save to Flash
**Bytes:** don't care  
**Effect:** Triggers `flash_data_write_back()` — persists all current settings

---

### cmd_id = 11 — Set Baud Rate
**cmd_para:** baud index (0=1M, 1=500k, 2=250k)  
**Effect:** Changes baud rate after 300 ms delay  
**Response:** `(cmd_id | (bps_index << 8) | can_id)` data=[all zeros]

---

### cmd_id = 12 — Enable Stall Protection
**Bytes:** don't care  
**Effect:** `motor_stall_protection_flag = 1`

---

### cmd_id = 13 — Disable Stall Protection
**Bytes:** don't care  
**Effect:** `motor_stall_protection_flag = 0`

---

### cmd_id = 14 — Enable Over-Value Protection
**Bytes:** don't care  
**Effect:** `motor_overvalue_protection_flag = 1`

---

### cmd_id = 15 — Disable Over-Value Protection
**Bytes:** don't care  
**Effect:** `motor_overvalue_protection_flag = 0`

---

### cmd_id = 17 — Read Function Parameter
**Data [0:1]:** `func_index` (uint16, see Function Index Table below)  
**Effect:** Reads specified parameter, returns it in feedback  
**Response feedback data:**
```
[0:1] = func_index (echo)
[2:3] = 0x0000 (reserved)
[4:7] = value (int32)
```

---

### cmd_id = 18 — Write Function Parameter
**Data [0:1]:** `func_index` (uint16)  
**Data [2:3]:** reserved (0x0000)  
**Data [4:7]:** `value` (int32)  
**Effect:** Writes parameter, returns feedback frame

---

### cmd_id = 19 — I2C Read via CAN (bridge mode)
Reads from another I2C device on the RollerCAN's I2C master bus.  
**Data [0:1]:** `func_index`  
**Data [2:3]:** I2C address  
**Effect:** Reads corresponding I2C register from connected device, returns in feedback

---

### cmd_id = 20 — I2C Write via CAN (bridge mode)
Writes to another I2C device on the RollerCAN's I2C master bus.

---

### cmd_id = 21 — Raw I2C Read via CAN
**Data [0]:** I2C address  
**Data [1]:** length (1–8)  
**Response:** raw bytes from I2C device

---

### cmd_id = 22 — Raw I2C Write via CAN
**cmd_para:** I2C address (bit 7 = stop bit flag)  
**Data [0]:** length (1–7)  
**Data [1..7]:** bytes to write

---

## 6.3 Function Index Table (cmd_id 17/18)

These indexes are used with cmd_id = 17 (read) and 18 (write):

| Index (hex) | Name | Type | Units / Notes |
|-------------|------|------|---------------|
| 0x7002 | FUNC_SAVE_FLASH | W | Write non-zero to save |
| 0x7003 | FUNC_REMOVE_PROTECTION | W | Write non-zero to clear stall |
| 0x7004 | FUNC_ON_OFF | R/W | 0=off, 1=on |
| 0x7005 | FUNC_RUN_MODE | R/W | 1=SPEED, 2=POS, 3=CURRENT, 4=DIAL |
| 0x7006 | FUNC_CURRENT_SETTING | R/W | mA × 100 (100000 = 1000 mA) |
| 0x700A | FUNC_SPEED_SETTING | R/W | RPM × 100 (100000 = 1000 RPM) |
| 0x7016 | FUNC_POSITION_SETTING | R/W | degrees × 100 (36000 = 360°) |
| 0x7017 | FUNC_POSITION_MAX_CURRENT | R/W | mA × 100 |
| 0x7018 | FUNC_SPEED_MAX_CURRENT | R/W | mA × 100 |
| 0x7020 | FUNC_SPEED_KP | R/W | Kp × 100000 |
| 0x7021 | FUNC_SPEED_KI | R/W | Ki × 10000000 |
| 0x7022 | FUNC_SPEED_KD | R/W | Kd × 100000 |
| 0x7023 | FUNC_POSITION_KP | R/W | Kp × 100000 |
| 0x7024 | FUNC_POSITION_KI | R/W | Ki × 10000000 |
| 0x7025 | FUNC_POSITION_KD | R/W | Kd × 100000 |
| 0x7030 | FUNC_READBACK_SPEED | R | RPM × 100 (read only) |
| 0x7031 | FUNC_READBACK_POSITION | R | degrees × 100 |
| 0x7032 | FUNC_READBACK_CURRENT | R | mA × 100 |
| 0x7033 | FUNC_DIAL_COUNTER | R/W | SmartKnob click position (int32) |
| 0x7034 | FUNC_VIN | R | mV × 10 (raw ADC × scale factor) |
| 0x7035 | FUNC_TEMP | R | Internal MCU temperature (°C × 1?) |
| 0x7040 | FUNC_OVERVOLTAGE_PROTECTION_RELEASE_MODE | R/W | 0=manual, 1=auto |
| 0x7041 | FUNC_MAX_STALL_PROTECTION_ATTEMPTS | R/W | 0–255, 0=unlimited |
| 0x7042 | FUNC_SPEED_MODE_STALL_THRESHOLD | R/W | RPM error threshold |
| 0x7043 | FUNC_SPEED_MODE_STALL_TIMEOUT | R/W | seconds until stall declared |
| 0x7044 | FUNC_POSITION_MODE_STALL_THRESHOLD | R/W | degree error threshold |
| 0x7045 | FUNC_POSITION_MODE_STALL_TIMEOUT | R/W | seconds |
| 0x7050 | FUNC_RGB_MODE | R/W | 0=firmware control, 1=external RGB |
| 0x7051 | FUNC_RGB_COLOR | R/W | 0x00RRGGBB |
| 0x7052 | FUNC_RGB_BRIGHTNESS | R/W | 0–100 |

---

## 6.4 I2C Protocol

The RollerCAN acts as an **I2C slave** at default address **0x64** (7-bit).

### Transaction Format

**Write (host → device):**
```
START | 0x64 W | reg_addr | data_byte [data_byte ...] | STOP
```
Where `reg_addr` is the first byte (register address), followed by one or more data bytes.

**Read (host → device → host):**
```
START | 0x64 W | reg_addr | STOP
START | 0x64 R | [data bytes] | STOP
```
The device pre-loads its TX buffer when it sees the register address in the first transaction.

---

## 6.5 I2C Register Map

### Control Registers (0x00–0x0F) — 1 byte each

| Reg | R/W | Description |
|-----|-----|-------------|
| 0x00 | R/W | Motor ON/OFF: 0=off, 1=on |
| 0x01 | R/W | Motor mode: 1=SPEED, 2=POS, 3=CURRENT, 4=DIAL |
| 0x02 | — | (reserved) |
| 0x03 | W | Remove stall protection (write non-zero) |
| 0x0A | R/W | Over-value protection flag |
| 0x0B | W | Remove stall (alternate, same as 0x03) |
| 0x0C | R | System status (0=STANDBY, 1=RUNNING, 2=ERROR) |
| 0x0D | R | Error code (bit 0=OVP, bit 1=STALLED, bit 2=OVER_VALUE) |
| 0x0E | R/W | Mode switch flag (enable mode change via long-press) |
| 0x0F | R/W | Motor stall protection flag (0=off, 1=on) |

### Communication Config (0x10–0x12) — 1 byte each

| Reg | R/W | Description |
|-----|-----|-------------|
| 0x10 | R/W | CAN node ID (0–254) |
| 0x11 | R/W | CAN baud rate index (0=1M, 1=500k, 2=250k) |
| 0x12 | R/W | LED brightness (0–100) |

### Speed Setpoint (0x40–0x43) — int32, little-endian

| Reg | Description |
|-----|-------------|
| 0x40 | Speed setpoint LSB |
| 0x41 | Speed setpoint byte 1 |
| 0x42 | Speed setpoint byte 2 |
| 0x43 | Speed setpoint MSB |

**Encoding:** `speed_point = RPM × 100`. Example: 1500 RPM → write `150000` = 0x000249F0.  
**Range:** ±2,147,483,647 (effectively ±21,474,836 RPM — motor-limited in practice).

### Position Max Current (0x20–0x23) — int32, little-endian

Limits the current output of the position PID loop.  
**Encoding:** mA × 100. Example: 500 mA → write `50000` = 0x0000C350.

### Speed Max Current (0x50–0x53) — int32, little-endian

Limits the current output of the speed PID loop.

### RGB Color (0x30–0x33) — 4 bytes

| Reg | Description |
|-----|-------------|
| 0x30 | Blue byte (B in RGB) |
| 0x31 | Green byte |
| 0x32 | Red byte |
| 0x33 | RGB mode: 0=firmware, 1=external |

To set a red LED: write `[0x30, 0x00, 0x00, 0xFF, 0x01]` (blue=0, green=0, red=255, mode=external).

### Misc Read-Only (0x34–0x3F)

| Reg | Description |
|-----|-------------|
| 0x34–0x37 | Input voltage (raw ADC × scale, int32) |
| 0x38–0x3B | MCU internal temperature (int32) |
| 0x3C–0x3F | SmartKnob click counter (int32) |

### Position Setpoint (0x80–0x83) — int32, little-endian

**Encoding:** degrees × 100. Example: 180° → write `18000` = 0x00004650.

### Position Readback (0x90–0x93) — int32, little-endian, read-only

**Encoding:** `mechanical_angle × 100`. Multi-turn, unbounded.

### Current Setpoint (0xB0–0xB3) — int32, little-endian

Used in `MODE_CURRENT` only.  
**Encoding:** mA × 100. Example: 500 mA → 50000.

### Current Readback (0xC0–0xC3) — int32, little-endian, read-only

**Encoding:** `ph_crrent_lpf × 100` (filtered phase current in mA).

### Speed PID Gains (0x70–0x7B) — 12 bytes total

| Regs | Parameter | Encoding |
|------|-----------|----------|
| 0x70–0x73 | Speed Kp | Kp × 100000 (int32) |
| 0x74–0x77 | Speed Ki | Ki × 10000000 (int32) |
| 0x78–0x7B | Speed Kd | Kd × 100000 (int32) |

All three can be written in a single burst starting at 0x70 with 12 bytes.

### Position PID Gains (0xA0–0xAB) — 12 bytes total

| Regs | Parameter | Encoding |
|------|-----------|----------|
| 0xA0–0xA3 | Position Kp | Kp × 100000 (int32) |
| 0xA4–0xA7 | Position Ki | Ki × 10000000 (int32) |
| 0xA8–0xAB | Position Kd | Kd × 100000 (int32) |

### Special Commands (0xF0–0xFF) — write-only

| Reg | Function |
|-----|---------|
| 0xF0 | Save to flash (write 0x01) |
| 0xF1 | Start encoder calibration (write 0x01) |
| 0xF2 | Commit calibration result to flash (write 0x01) |
| 0xFD | System reset (write 0x01) |
| 0xFE | Read firmware version (read-only) |
| 0xFF | Read/write I2C address (write 0x01–0x7F to change, saved to flash) |

---

## 6.6 Speed Readback (0x60–0x63) — int32, little-endian, read-only

**Encoding:** `motor_rpm × 100`. Example: 1234.5 RPM → readback = 123450.

---

## 6.7 Error Codes

| Bit | Constant | Cause | Clearing |
|-----|----------|-------|---------|
| 0 | `ERR_OVER_VOLTAGE` | Input voltage > 18 V | Reduce voltage; auto-clear at <17.5 V if mode = auto |
| 1 | `ERR_STALLED` | Motor stalled (speed error + current >500 mA for timeout) | Send CMD 9 (CAN) or write I2C reg 0x03 |
| 2 | `ERR_OVER_VALUE` | Position overflow (`int32` exceeded) | Reduce position target or disable protection |

---

## 6.8 Practical CAN Session Example

Bring up a motor to 500 RPM over CAN (node ID 0xA8, host replies on ID 0xFF):

```
# 1. Ping
TX: ID=0x0000_00A8  Data=[0]*8

# 2. Set mode to SPEED
TX: ID=0x1200FF_A8  (cmd_id=18, option=0xFF)
    Data=[05,70, 00,00, 01,00,00,00]  (func=0x7005, value=1=MODE_SPEED)

# 3. Set speed = 500 RPM (500*100=50000=0x0000C350)
TX: ID=0x1200FF_A8
    Data=[0A,70, 00,00, 50,C3,00,00]  (func=0x700A, value=50000)

# 4. Motor ON
TX: ID=0x0300FF_A8  (cmd_id=3)
    Data=[0]*8
```

All frames are 8-byte extended-ID CAN. Each one gets a response on cmd_id=2.

---

## 6.9 I2C Session Example (Arduino pseudocode)

```cpp
#define ADDR 0x64

// Set mode to POSITION
Wire.beginTransmission(ADDR);
Wire.write(0x01);   // register: motor mode
Wire.write(0x02);   // value: MODE_POS
Wire.endTransmission();

// Set target position to 90.00 degrees (9000)
int32_t pos = 9000;
Wire.beginTransmission(ADDR);
Wire.write(0x80);
Wire.write((pos >> 0)  & 0xFF);
Wire.write((pos >> 8)  & 0xFF);
Wire.write((pos >> 16) & 0xFF);
Wire.write((pos >> 24) & 0xFF);
Wire.endTransmission();

// Motor ON
Wire.beginTransmission(ADDR);
Wire.write(0x00);   // register: on/off
Wire.write(0x01);   // value: ON
Wire.endTransmission();

// Read actual position
Wire.beginTransmission(ADDR);
Wire.write(0x90);   // position readback register
Wire.endTransmission(false);  // repeated start

Wire.requestFrom(ADDR, 4);
int32_t actual_pos = Wire.read() | (Wire.read() << 8) |
                     (Wire.read() << 16) | (Wire.read() << 24);
// actual_pos / 100.0 = degrees
```

---

## 6.10 Firmware Version Detection

```
Read register 0xFE → uint8 firmware version
Current version: 2 (defined as FIRMWARE_VERSION = 2 in main.h)
```
