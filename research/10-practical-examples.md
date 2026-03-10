# Chapter 10 — Practical Examples

This chapter provides real-world code snippets and workflows for controlling the RollerCAN via CAN bus and I2C. The examples assume the default firmware configuration (CAN ID 0xA8, I2C address 0x64, 1 Mbit/s CAN baud).

---

## 10.1 Robotic Joint with Position Control (Arduino / CAN)

This example assumes you have an ESP32 or Arduino with a CAN transceiver connected to the RollerCAN. It moves the joint to 90°, waits 2 seconds, then moves to -90°.

```cpp
#include <CAN.h> // Generic CAN library

#define ROLLER_CAN_ID 0xA8
#define HOST_CAN_ID   0xFF

void sendCANCommand(uint8_t cmd_id, uint16_t func, int32_t value) {
  // Construct 29-bit Extended ID: [cmd_id:5][func_high:8][host_id:8][node_id:8]
  // Wait, looking at the firmware's fdcan.c:
  // Identifier = ((cmd_id << 24) | (option << 8) | node_id)
  // For CMD 18 (Write): rx_data[0:1] = func, rx_data[4:7] = value
  
  uint32_t id = (cmd_id << 24) | (HOST_CAN_ID << 8) | ROLLER_CAN_ID;
  
  CAN.beginExtendedPacket(id, 8);
  CAN.write(func & 0xFF);          // func LSB
  CAN.write((func >> 8) & 0xFF);   // func MSB
  CAN.write(0x00);                 // reserved
  CAN.write(0x00);                 // reserved
  CAN.write(value & 0xFF);         // value LSB
  CAN.write((value >> 8) & 0xFF);
  CAN.write((value >> 16) & 0xFF);
  CAN.write((value >> 24) & 0xFF); // value MSB
  CAN.endPacket();
}

void setup() {
  CAN.begin(1000E3); // 1 Mbit/s
  
  // 1. Set mode to POSITION (func 0x7005, value 2)
  sendCANCommand(18, 0x7005, 2);
  delay(10);
  
  // 2. Set max position current to 800 mA (func 0x7017, value 80000)
  sendCANCommand(18, 0x7017, 80000);
  delay(10);
  
  // 3. Turn motor ON (CMD 3)
  uint32_t on_id = (3 << 24) | (HOST_CAN_ID << 8) | ROLLER_CAN_ID;
  CAN.beginExtendedPacket(on_id, 8);
  for(int i=0; i<8; i++) CAN.write(0);
  CAN.endPacket();
}

void loop() {
  // Move to 90 degrees (90.00 * 100 = 9000)
  sendCANCommand(18, 0x7016, 9000);
  delay(2000);
  
  // Move to -90 degrees (-9000)
  sendCANCommand(18, 0x7016, -9000);
  delay(2000);
}
```

---

## 10.2 Continuous Rotation with Speed Control (Python / Linux SocketCAN)

If you are using a Raspberry Pi or Linux machine with a CAN hat (`can0` interface):

```python
import can
import time
import struct

# Setup CAN bus
bus = can.interface.Bus(channel='can0', bustype='socketcan', bitrate=1000000)

NODE_ID = 0xA8
HOST_ID = 0xFF

def write_param(func_index, value):
    can_id = (18 << 24) | (HOST_ID << 8) | NODE_ID
    # Pack: func (uint16), reserved (uint16), value (int32), little-endian
    data = struct.pack('<HHi', func_index, 0, value)
    msg = can.Message(arbitration_id=can_id, data=data, is_extended_id=True)
    bus.send(msg)

def motor_on():
    can_id = (3 << 24) | (HOST_ID << 8) | NODE_ID
    msg = can.Message(arbitration_id=can_id, data=[0]*8, is_extended_id=True)
    bus.send(msg)

# 1. Set mode to SPEED (1)
write_param(0x7005, 1)
time.sleep(0.01)

# 2. Motor ON
motor_on()
time.sleep(0.01)

# 3. Spin at 500 RPM (50000)
print("Spinning at 500 RPM...")
write_param(0x700A, 50000)

try:
    while True:
        # Read telemetry feedback messages from the bus
        msg = bus.recv(timeout=0.1)
        if msg and ((msg.arbitration_id >> 24) & 0xFF) == 2:
            # Unpack feedback: RPM(int16), Pos(int16), Current(int16), Vin(int16)
            rpm, pos, cur, vin = struct.unpack('<hhhh', msg.data)
            print(f"Telemetry -> RPM: {rpm}, Cur: {cur} mA, Vin: {vin/100:.2f} V")
except KeyboardInterrupt:
    # Stop motor on exit
    write_param(0x700A, 0)
    print("Stopped.")
```

---

## 10.3 Reading Telemetry over I2C

To fetch the current RPM, Position, Current, and Voltage via I2C, you read registers `0x60` through `0x63` (for speed) or the block at `0x34` (for voltage/temp).

```cpp
#include <Wire.h>

#define ADDR 0x64

void setup() {
  Wire.begin();
  Serial.begin(115200);
}

int32_t readInt32(uint8_t reg) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.endTransmission(false); // repeated start
  
  Wire.requestFrom((uint8_t)ADDR, (uint8_t)4);
  if (Wire.available() == 4) {
    uint8_t b0 = Wire.read();
    uint8_t b1 = Wire.read();
    uint8_t b2 = Wire.read();
    uint8_t b3 = Wire.read();
    return (int32_t)(b0 | (b1 << 8) | (b2 << 16) | (b3 << 24));
  }
  return 0;
}

void loop() {
  int32_t rpm_raw = readInt32(0x60);
  int32_t pos_raw = readInt32(0x90);
  int32_t cur_raw = readInt32(0xC0);
  
  float rpm = rpm_raw / 100.0f;
  float pos = pos_raw / 100.0f;
  float current_mA = cur_raw / 100.0f;
  
  Serial.print("RPM: "); Serial.print(rpm);
  Serial.print(" | Pos: "); Serial.print(pos);
  Serial.print(" | Cur: "); Serial.println(current_mA);
  
  delay(100);
}
```

---

## 10.4 Custom Motion Profiles (Trapezoidal)

The position PID handles stabilization, but jumping from 0° to 180° instantly creates a huge error spike, saturating the current limit and causing aggressive, uncontrolled acceleration.

To create smooth, robotic movements, you must implement a **trajectory generator** on the host controller that feeds intermediate setpoints to the RollerCAN at a high rate (e.g., 50 Hz).

### Host-Side Trapezoidal Logic

```python
# Pseudocode for host controller
def move_trapezoidal(start_pos, target_pos, max_vel, accel, dt=0.02):
    current_pos = start_pos
    current_vel = 0.0
    direction = 1 if target_pos > start_pos else -1
    
    while abs(target_pos - current_pos) > 0.1:
        # Distance remaining
        dist = abs(target_pos - current_pos)
        
        # Braking distance needed at current velocity
        brake_dist = (current_vel * current_vel) / (2.0 * accel)
        
        if dist <= brake_dist:
            # Decelerate
            current_vel -= accel * dt
        elif current_vel < max_vel:
            # Accelerate
            current_vel += accel * dt
            
        current_vel = max(0.0, min(current_vel, max_vel))
        current_pos += direction * current_vel * dt
        
        # Send current_pos to RollerCAN via CAN CMD 18 / func 0x7016
        set_position(int(current_pos * 100))
        time.sleep(dt)
```

By streaming intermediate setpoints, the RollerCAN's internal PID only has to correct small, incremental errors, resulting in buttery-smooth, silent motion.

---

## 10.5 First Power-On Checklist

If you are modifying the firmware or wiring a bare RollerCAN for the first time, follow this sequence to avoid damaging the hardware:

1. **Current Limit Check:**
   Before turning the motor on, write a very low maximum current (e.g., `max_speed_current = 20000` for 200 mA). If your PID is unstable, the motor will weakly vibrate instead of violently oscillating or burning up.

2. **Encoder Verification:**
   Keep the motor `OFF`. Spin the rotor by hand and read the `FUNC_READBACK_POSITION` telemetry. Ensure the angle smoothly increases and wraps correctly. If it randomly jumps, the SPI communication to the TLI5012B is failing.

3. **Open-Loop Test (Voltage Mode):**
   If you implemented the custom Voltage mode (Chapter 8), apply a small `Uq` command (e.g., 1.0 V). The motor should spin smoothly. If it vibrates or runs rough, the encoder calibration offset is wrong.

4. **Closed-Loop Speed Test:**
   Set mode to `SPEED`. Command 100 RPM. The motor should spin up silently and hold exactly 100 RPM.

5. **Stall Protection Test:**
   While spinning at 100 RPM, grab the rotor and stall it by force. After ~3 seconds (default `SPEED_MODE_STALL_TIMEOUT`), the LED should turn red/error state, and the motor should go limp. Send CMD 9 to recover.
