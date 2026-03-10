# Chapter 08 — Editing the Firmware

## 8.1 Toolchain Options

The firmware repo provides a **Keil MDK (µVision) project** as the official build system.
Alternatively, you can build with the GNU ARM toolchain using a Makefile you create.

### Option A: Keil µVision (Recommended for M5Stack workflow)

**File:** `code/ROLLERCAN/MDK-ARM/ROLLERCAN.uvprojx`

1. Install Keil MDK-ARM (free for STM32G4 up to 32 KB; the G431 needs 128 KB → paid)
   - Alternative: MDK Community Edition (free with limitations)
2. Install DFP (Device Family Pack) for STM32G4: `STM32G4xx_DFP`
3. Open `ROLLERCAN.uvprojx` in µVision
4. Build: **Project → Build Target** (F7)
5. Output: `code/ROLLERCAN/MDK-ARM/ROLLERCAN/ROLLERCAN.axf` and `.bin`/`.hex`

**Project settings:**
```
Device:  STM32G431CBUx
CPU:     Cortex-M4 + FPU, FLASH(0x08000000, 128KB), RAM(0x20000000, 32KB)
Include: ../Core/Inc;../Drivers/.../Inc;../MyFile/inc;../Drivers/CMSIS/DSP/Include;../U8g2_lib
```

---

### Option B: GNU arm-none-eabi-gcc (Open Source)

1. Install: `sudo apt install gcc-arm-none-eabi binutils-arm-none-eabi`
2. Create a Makefile (example below):

```makefile
# Minimal Makefile for RollerCAN
TARGET = ROLLERCAN
BUILD_DIR = build

# Sources — match what Keil includes
SRCS  = code/ROLLERCAN/Core/Src/main.c
SRCS += code/ROLLERCAN/Core/Src/tim.c
SRCS += code/ROLLERCAN/Core/Src/fdcan.c
SRCS += code/ROLLERCAN/Core/Src/i2c.c
SRCS += code/ROLLERCAN/Core/Src/i2c_ex.c
SRCS += code/ROLLERCAN/Core/Src/adc.c
SRCS += code/ROLLERCAN/Core/Src/dma.c
SRCS += code/ROLLERCAN/Core/Src/spi.c
SRCS += code/ROLLERCAN/Core/Src/gpio.c
SRCS += code/ROLLERCAN/Core/Src/flash.c
SRCS += code/ROLLERCAN/Core/Src/stm32g4xx_hal_msp.c
SRCS += code/ROLLERCAN/Core/Src/stm32g4xx_it.c
SRCS += code/ROLLERCAN/Core/Src/system_stm32g4xx.c
SRCS += code/ROLLERCAN/MyFile/src/motordriver.c
SRCS += code/ROLLERCAN/MyFile/src/mysys.c
SRCS += code/ROLLERCAN/MyFile/src/pid_controller.c
SRCS += code/ROLLERCAN/MyFile/src/encoder.c
SRCS += code/ROLLERCAN/MyFile/src/tle5012b.c
SRCS += code/ROLLERCAN/MyFile/src/myadc.c
SRCS += code/ROLLERCAN/MyFile/src/smart_knob.c
SRCS += code/ROLLERCAN/MyFile/src/ws2812.c
SRCS += code/ROLLERCAN/MyFile/src/oled_u8g2.c
SRCS += code/ROLLERCAN/MyFile/src/u8g2_disp_fun.c
SRCS += code/ROLLERCAN/MyFile/src/button.c
# + HAL source files, CMSIS, u8g2 library

INCLUDES  = -Icode/ROLLERCAN/Core/Inc
INCLUDES += -Icode/ROLLERCAN/Drivers/STM32G4xx_HAL_Driver/Inc
INCLUDES += -Icode/ROLLERCAN/Drivers/CMSIS/Device/ST/STM32G4xx/Include
INCLUDES += -Icode/ROLLERCAN/Drivers/CMSIS/Include
INCLUDES += -Icode/ROLLERCAN/Drivers/CMSIS/DSP/Include
INCLUDES += -Icode/ROLLERCAN/MyFile/inc
INCLUDES += -Icode/ROLLERCAN/U8g2_lib

CPU = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard

CFLAGS = $(CPU) -O2 -g -Wall
CFLAGS += -DSTM32G431xx -DUSE_HAL_DRIVER -DARM_MATH_CM4
CFLAGS += $(INCLUDES)

LDFLAGS = $(CPU) -T STM32G431CBUX_FLASH.ld  # linker script
LDFLAGS += -Wl,-Map=$(BUILD_DIR)/$(TARGET).map
LDFLAGS += -specs=nano.specs -lnosys

# ... (standard Makefile rules for .o and .elf)
```

You'll also need the linker script. Extract it from the Keil project's scatter file or write
one based on the STM32G431 memory map.

---

## 8.2 Application Load Address

The application starts at **0x08002000**, not 0x08000000, because the first 8 KB is reserved
for the I2C bootloader (`Bootloader_g431`).

```c
// main.c
#define APPLICATION_ADDRESS  ((uint32_t)0x08002000)
```

**Linker script must set:**
```ld
MEMORY {
    FLASH (rx) : ORIGIN = 0x08002000, LENGTH = 120K  /* 128K - 8K bootloader */
    RAM (xrw)  : ORIGIN = 0x20000000, LENGTH = 32K
}
```

> ⚠️ **Gotcha:** If you flash an ELF/hex that starts at 0x08000000, you will overwrite the
> bootloader. The bootloader allows firmware updates via I2C, so losing it means you'll need
> an SWD programmer to recover.

---

## 8.3 Flashing via SWD (Recommended)

SWD (Serial Wire Debug) is the standard ARM Cortex-M debug interface. Pins: SWDIO, SWDCLK.

### Tools

| Tool | Software | Notes |
|------|----------|-------|
| ST-Link v2 | STM32CubeProgrammer / OpenOCD | Cheapest, official ST option |
| ST-Link v3 | STM32CubeProgrammer | Faster, better reset |
| J-Link (Segger) | J-Link Commander / Ozone | Professional, supports SWV trace |
| OpenOCD | GDB server | Open source, works with J-Link or ST-Link |

### SWD Pinout on RollerCAN

The board exposes SWD pads (check PCB for label, usually near MCU):
- **SWDIO** — PA13
- **SWDCLK** — PA14
- **RESET** — NRST (optional but useful)
- **GND** — common ground
- **3.3V** — do NOT power from programmer if board is already powered

### Flashing with STM32CubeProgrammer

```bash
# Command-line (Linux/macOS)
STM32_Programmer_CLI -c port=SWD -w ROLLERCAN.hex -v --start

# Or using the GUI: Connecting, Open file, Download
```

### Flashing with OpenOCD + GDB

```bash
# openocd.cfg
source [find interface/stlink.cfg]
source [find target/stm32g4x.cfg]

# Flash command
openocd -f openocd.cfg -c "program ROLLERCAN.bin 0x08002000 verify reset exit"
```

### Flashing via I2C Bootloader

The onboard bootloader can update firmware over I2C:
- Use M5Stack's firmware update tool (check docs)
- Or implement the I2C bootloader protocol from `Bootloader_g431/Core/Src/main.c`

---

## 8.4 Common Firmware Modifications

### 8.4.1 Changing Default PID Gains

In `mysys.c`, find and modify:

```c
// BEFORE:
float speed_pid_float[3] = {15.0f, 0.01f, 400.0f};
float pos_pid_float[3]   = {15.0f, 0.000003f, 400.0f};

// AFTER (example — more aggressive speed loop):
float speed_pid_float[3] = {25.0f, 0.05f, 500.0f};
float pos_pid_float[3]   = {20.0f, 0.000005f, 600.0f};
```

Remember the integer storage must also match if you rely on CAN/I2C readback:
```c
// These will be overwritten at startup from speed_pid_float, so just change the float above
int32_t speed_pid_int[3] = {...};  // auto-populated by init_pid()
```

### 8.4.2 Changing Current Limits

In `motordriver.c`:
```c
// Current limit for PI output:
CurrentLoopCalc(6.4f);  // 6.4 ADC-units max → 6.4/1.25 ≈ 5.1A (but motor limit is 1.2A)
```

In `mysys.c`, the motor-level limits:
```c
// Maximum current per mode (mA × 100)
// Default max_pos_current = 100000 → 1000 mA
// Default max_speed_current = 100000 → 1000 mA
// For 0.5A continuous:
int32_t max_speed_current = 50000;   // 500 mA
int32_t max_pos_current   = 50000;   // 500 mA
```

### 8.4.3 Adding a New CAN Command

Example: add cmd_id = 25 to set a custom parameter.

In `fdcan.c`, inside `HAL_FDCAN_RxFifo0Callback()`:
```c
// In the switch(cmd_id) block:
case 25:
    // Your custom command
    my_custom_param = (int32_t)((rx_data[3] << 24) | (rx_data[2] << 16) |
                                 (rx_data[1] << 8)  |  rx_data[0]);
    my_tx_option = feedback_option_data(can_id, data);
    FDCAN1_Send_Msg(2, my_tx_option, option, data);
    break;
```

> ⚠️ **Gotcha:** cmd_id > 24 is fine but remember the ID field is 5 bits (max 31). Also,
> the CAN filter only passes frames where `node_id` in bits [7:0] matches `can_id`. To
> test, send: `ID = (25 << 24) | (0xFF << 8) | can_id`.

### 8.4.4 Adding a New I2C Register

In `main.c`, in `Slave_Complete_Callback()`:
```c
// In the write handler (len > 1 branch):
else if (rx_data[0] == 0xC8) {  // new register 0xC8
    my_new_param = rx_data[1];
    // do something with it
}

// In the read handler (len == 1 branch):
else if (rx_data[0] == 0xC8) {
    uint8_t response = my_new_param;
    i2c1_set_send_data(&response, 1);
}
```

### 8.4.5 Changing PWM Frequency

In `tim.c`, `MX_TIM1_Init()`:
```c
// Current: Period = 1000 → 85 kHz switching (estimated)
htim1.Init.Period = 500;   // 2× higher → 170 kHz (tighter deadtime required)
htim1.Init.Period = 2000;  // 2× lower  → 42 kHz (more current ripple)
```

Also update `TS` macro in `motordriver.c`:
```c
#define TS 500   // must match TIM1 ARR
```

> ⚠️ **Gotcha:** Changing PWM frequency affects:
> 1. Loop_FOC rate (every 3 updates)
> 2. Current ripple (lower frequency → more ripple → louder motor, less efficient sensing)
> 3. ADC trigger timing (CCR4 = 995 must be < new ARR)

### 8.4.6 Modifying Control Modes

To add a new control mode (e.g., `MODE_VOLTAGE = 5`):

1. Add to the enum in `mysys.h`:
   ```c
   typedef enum {
       MODE_SPEED = 1, MODE_POS, MODE_CURRENT, MODE_DIAL,
       MODE_VOLTAGE = 5,   // NEW
       MODE_MAX
   } motor_mode_t;
   ```

2. Add handler in the TIM1 ISR (in `mysys.c`):
   ```c
   case MODE_VOLTAGE:
       if (sys_status == SYS_RUNNING) voltage_control_pid();
       break;
   ```

3. Implement `voltage_control_pid()`:
   ```c
   void voltage_control_pid(void) {
       // Direct Uq command (no current feedback)
       // MotorDriverSetUq(voltage_setpoint);
   }
   ```

4. Update CAN/I2C handlers to accept the new mode value.

---

## 8.5 Safe Build and Flash Workflow

1. **Don't modify CubeMX-generated files** (marked with `/* USER CODE BEGIN/END */`).
   Add your code only in the `USER CODE` blocks — this survives CubeMX regeneration.

2. **Backup current flash** before first modification:
   ```bash
   STM32_Programmer_CLI -c port=SWD -r 0x08000000 0x20000 backup.bin
   ```

3. **Verify the build compiles clean** with zero warnings on critical files before flashing.

4. **Test with motor disabled first:** After flashing, read back via I2C/CAN before enabling
   the motor. Verify firmware version, basic registers respond correctly.

5. **Use the OLED** — it shows errors and mode status. If the motor enters error state
   immediately, you can diagnose without a CAN sniffer.

6. **Keep one known-good binary** that you can re-flash if needed.

---

## 8.6 Debugging Techniques

### OLED Display
The OLED shows `motor_rpm`, `mechanical_angle`, `ph_crrent_lpf`, `vol_lpf`, error codes,
and PID values. This is often sufficient for initial debugging.

### CAN/I2C Telemetry
Every CAN feedback frame includes RPM, position, current, voltage. Poll at 100 Hz for
near-real-time data.

### SWD Live Watch (STM32CubeIDE / J-Link)
With an SWD debugger connected, you can:
- Set breakpoints (use sparingly — breaks FOC timing)
- Watch variables live (without stopping): global variables in `mysys.c` (motor_rpm,
  mechanical_angle, ph_crrent_lpf) and `motordriver.c` (id, iq, ud, uq, eAngle_360)
- Use Cortex-M4 ITM (SWO) for printf-style tracing at full speed

### PB9 Debug Toggle
The firmware toggles PB9 high/low around `Loop_FOC()`:
```c
GPIOB->BSRR = GPIO_PIN_9;   // set high
MotorDriverProcess();
GPIOB->BRR  = GPIO_PIN_9;   // set low
```
Measure the PB9 pulse width with an oscilloscope to verify FOC execution time.

---

## 8.7 Memory Budget

With 128 KB flash and 32 KB SRAM:

| Region | Size | Notes |
|--------|------|-------|
| Bootloader | 8 KB | 0x08000000–0x08001FFF |
| Application code + constants | ~60–80 KB | 0x08002000+ |
| HAL + CMSIS DSP | ~20 KB | Included in application |
| u8g2 library | ~5 KB | Included |
| Stack (main) | 2 KB | Grows down from SRAM top |
| Stack (ISR) | 1 KB | ISR shares main stack |
| Global vars | ~8 KB | mysys + motordriver globals |
| ADC DMA buffer | 256 bytes | |

If you add significant features, watch the linker map for flash overflow.
