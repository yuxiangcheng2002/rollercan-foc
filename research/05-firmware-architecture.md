# Chapter 05 — Firmware Architecture

## 5.1 Repository Structure

```
M5Unit-RollerCAN-Internal-FW/
├── code/
│   ├── ROLLERCAN/          ← main application firmware
│   │   ├── Core/
│   │   │   ├── Inc/        ← STM32CubeMX-generated headers
│   │   │   │   ├── main.h, tim.h, fdcan.h, i2c.h, spi.h, adc.h, dma.h
│   │   │   │   ├── gpio.h, flash.h, i2c_ex.h
│   │   │   └── Src/        ← STM32CubeMX-generated source + user code
│   │   │       ├── main.c           ← startup, I2C command handler
│   │   │       ├── tim.c            ← TIM1 PWM config
│   │   │       ├── fdcan.c          ← CAN init + RX callback + command parser
│   │   │       ├── i2c.c            ← I2C peripheral config
│   │   │       ├── i2c_ex.c         ← I2C slave interrupt handler (LL)
│   │   │       ├── adc.c, dma.c     ← ADC/DMA for current sensing
│   │   │       ├── spi.c            ← SPI for encoder
│   │   │       ├── flash.c          ← parameter storage
│   │   │       └── gpio.c           ← GPIO configuration
│   │   ├── MyFile/
│   │   │   ├── Inc/
│   │   │   │   ├── motordriver.h    ← FOC engine API
│   │   │   │   ├── mysys.h          ← system globals, mode enum
│   │   │   │   ├── pid_controller.h ← PID library API
│   │   │   │   ├── encoder.h        ← encoder accumulator
│   │   │   │   ├── tle5012b.h / encoder.h (TLI5012B SSC driver)
│   │   │   │   ├── smart_knob.h     ← haptic detent control
│   │   │   │   ├── ws2812.h         ← LED driver
│   │   │   │   ├── oled_u8g2.h      ← OLED helpers
│   │   │   │   └── myadc.h          ← ADC helpers
│   │   │   └── Src/
│   │   │       ├── motordriver.c    ← Clarke/Park/SVM/CurrentPI
│   │   │       ├── mysys.c          ← Main ISR, loop dispatch, PID calls
│   │   │       ├── pid_controller.c ← Discrete PID implementation
│   │   │       ├── encoder.c        ← Encoder accumulation with wrap handling
│   │   │       ├── tle5012b.c       ← TLI5012B SPI read
│   │   │       ├── smart_knob.c     ← SmartKnob haptic mode
│   │   │       ├── ws2812.c         ← WS2812 DMA driver
│   │   │       ├── oled_u8g2.c / u8g2_disp_fun.c ← OLED rendering
│   │   │       ├── myadc.c          ← ADC zero-cal, filtering
│   │   │       └── button.c         ← Debounced button handler
│   │   ├── U8g2_lib/       ← u8g2 display library (BSD)
│   │   └── Drivers/        ← ST HAL + CMSIS (not modified)
│   └── Bootloader_g431/    ← 8KB I2C bootloader (separate project)
│       └── Core/...
├── doc/                    ← documentation
└── *.md                    ← repo documentation
```

Two separate firmware projects:
1. **`Bootloader_g431/`** — an 8 KB I2C bootloader that lives at `0x08000000`. It checks if
   a new firmware is available via I2C and flashes it.
2. **`ROLLERCAN/`** — the main application, linked at `0x08002000` (after the 8 KB bootloader).

---

## 5.2 Startup Sequence

```
main()
├── IAP_Set()               ← relocate interrupt vector table to SRAM (for bootloader compatibility)
├── HAL_Init()              ← SysTick, HAL base init
├── SystemClock_Config()    ← PLL to 170 MHz
├── MX_GPIO_Init()
├── MX_DMA_Init()
├── MX_ADC1_Init()
├── MX_FDCAN1_Init() or skipped
├── MX_I2C1_Init()
├── MX_SPI1_Init()
├── MX_TIM1_Init()
├── MX_TIM3_Init()          ← WS2812 PWM
├── InitMysys()             ← USER CODE: full system init
└── LoopMysys()             ← USER CODE: infinite main loop (never returns)
```

### IAP_Set() — Vector Table Relocation

```c
void IAP_Set() {
    uint32_t *pVecTab = (uint32_t *)(0x20000000);  // SRAM start
    for (int i = 0; i < 48; i++)
        *(pVecTab++) = *(__IO uint32_t*)(APPLICATION_ADDRESS + (i<<2));
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_SYSCFG_REMAPMEMORY_SRAM();  // remap SRAM to 0x00000000
}
```

This copies the interrupt vector table from Flash (at 0x08002000) to SRAM and then remaps
SRAM to address 0x00000000. This is required when the bootloader hands off execution to the
application — the Cortex-M expects the vector table at address 0.

---

## 5.3 InitMysys() — System Initialization

```c
void InitMysys(void) {
    // 1. Initialize state variables
    encoder_absolute_angle_new = 0;
    mechanical_turns = 0;
    
    // 2. Enable DRV8311 current sense
    GPIOB->BSRR = 1 << 1;
    
    // 3. ADC init and zero calibration
    MyADCInit();
    TIM1->CCR4 = 995;            // ADC trigger near top of PWM cycle
    
    // 4. Start TIM1 PWM channels 1–3
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_Delay(20);
    
    // 5. Enable TIM1 update interrupt (the main FOC timing source)
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);
    
    // 6. Motor driver and encoder init
    MotorDriverInit();
    MyADCZeroCal();
    EncoderInit();
    HAL_Delay(300);
    
    // 7. Load flash parameters
    init_flash_data();
    
    // 8. OLED init
    u8g2Init(&u8g2);
    if (!HAL_GPIO_ReadPin(SYS_SW_GPIO_Port, SYS_SW_Pin))
        u8g2_disp_menu_init();  // button held at boot → menu mode
    
    // 9. PID init
    init_pid();
    
    // 10. Communication interface init
    if (comm_type == COMM_TYPE_I2C)
        user_i2c_init(), i2c1_it_enable();
    else if (comm_type == COMM_TYPE_CAN)
        user_fdcan_init();
    else if (comm_type == COMM_TYPE_CAN_I2C)
        user_i2c_init(), I2C1_Start(), user_fdcan_init();
    
    u8g2_disp_init();
}
```

---

## 5.4 TIM1 Update ISR — The Master Clock

`TIM1_UP_TIM16_IRQHandler()` in `mysys.c` is the heartbeat of the entire system.
It fires at the TIM1 PWM frequency (center-aligned → fires at top AND bottom of the
counter, but only top with TIM_IT_UPDATE).

```c
void TIM1_UP_TIM16_IRQHandler(void) {
    __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_UPDATE);

    // Loop_FOC: every 3 interrupts (~3.9 kHz)
    if (counter_loop_foc < 2)
        counter_loop_foc++;
    else {
        counter_loop_foc = 0;
        Loop_FOC();
    }

    // Loop_Control: every 10 interrupts (~1.18 kHz)
    if (counter_loop_control < 9)
        counter_loop_control++;
    else {
        counter_loop_control = 0;
        Loop_Control();
    }

    // PID compute: every 11 interrupts (~1.07 kHz)
    if (pid_compute_counter < 10)
        pid_compute_counter++;
    else {
        pid_compute_counter = 0;
        switch (motor_mode) {
            case MODE_SPEED:   if (sys_status == SYS_RUNNING) speed_pid();   break;
            case MODE_POS:     if (sys_status == SYS_RUNNING) pos_pid();     break;
            case MODE_CURRENT: /* direct current — no PID needed */          break;
            case MODE_DIAL:    handle_smart_knob();                          break;
            case MODE_SPEED_ERR_PROTECT: /* stall recovery */                break;
            case MODE_POS_ERR_PROTECT:   /* stall recovery */                break;
        }
    }
}
```

### Timing Budget

| Task | Period | Max duration |
|------|--------|-------------|
| Total ISR at FOC rate | ~255 μs | Must complete in <255 μs |
| Loop_FOC (Clarke/Park/PI/SVM) | ~255 μs | ~50 μs (estimated) |
| Loop_Control (speed calc) | ~850 μs | ~30 μs (estimated) |
| PID compute | ~935 μs | ~20 μs (estimated) |

> ⚠️ **Gotcha:** The ISR is nested — if Loop_Control takes too long, it delays the next
> Loop_FOC. The STM32G4's Cortex-M4 with FPU handles sinf/cosf in ~10–20 cycles each, so
> the Clarke/Park/SVM operations fit comfortably within the budget.

---

## 5.5 Loop_FOC() — The Inner Control Loop

```c
void Loop_FOC(void) {
    GPIOB->BSRR = GPIO_PIN_9;      // debug: PB9 high
    MotorDriverProcess();           // Clarke/Park, current PI, SVM, PWM update
    MyAdcProcess();                 // read ADC, apply zero-cal, update ia,ib,ic
    GPIOB->BRR  = GPIO_PIN_9;      // debug: PB9 low
}
```

`MotorDriverProcess()` in `motordriver.c` does the complete FOC pipeline:

```c
void MotorDriverProcess(void) {
    // 1. Read encoder and compute electrical angle
    angle_get = 16383 - EncoderGetAngle();       // invert for motor direction
    angle_corrected = angle_get - angle_offset;   // apply calibration
    eangle_get = (angle_corrected * 360 * 7 / 16383) % 360;  // mechanical → electrical
    eangle_get = (eangle_get + 90) % 360;         // 90° offset for correct phase

    // 2. In normal run mode:
    eAngle_360 = eangle_get;

    switch (motor_driver_cal_flag) {
    case 0:  // Normal operation
        Clarke_Park(ia, ib, ic);        // measure currents → id, iq
        CurrentLoopCalc(6.4f);          // PI on id, iq → ud, uq
        vbusLimitCalc(vbus);            // voltage limit
        InversePark();                   // ud, uq → uAlpha, uBeta
        SVMGenerate(vbus);              // → CCR1/CCR2/CCR3
        break;

    case 1:  // Encoder calibration
        // Force angle to 0, apply iq = 1200 mA for 28000 cycles
        // then read encoder position as offset
        ...

    case 2:  // Calibration complete
        ...
    }
}
```

### `MyAdcProcess()` — Current Reading

```c
// myadc.c
void MyAdcProcess(void) {
    // ADC DMA has already moved values to adc_buf[]
    // Apply zero-calibration (offset measured at startup with motor stopped)
    adc_current_pha = (int32_t)adc_buf[0] - adc_zero[0];
    adc_current_phb = (int32_t)adc_buf[1] - adc_zero[1];
    // ic = -(ia + ib) for balanced system
    adc_current_phc = -(adc_current_pha + adc_current_phb);
    // Export to motordriver
    ia = adc_current_pha;
    ib = adc_current_phb;
    ic = adc_current_phc;
}
```

---

## 5.6 Loop_Control() — Outer Measurement Loop

```c
void Loop_Control(void) {
    // 1. Update encoder absolute angle + turn count
    encoder_absolute_angle_old = encoder_absolute_angle_new;
    encoder_absolute_angle_new = MotorDriverGetMechanicalAngle() / 10.0f;

    // Detect wrap-around
    if (angle_new < 90 && angle_old > 180) mechanical_turns += 1.0f;
    if (angle_new > 180 && angle_old < 90) mechanical_turns -= 1.0f;

    mechanical_angle = 360.0f * mechanical_turns + angle_new;  // unbounded

    // 2. Phase current (low-pass filtered)
    ph_current_rt = MotorDriverGetPhaseCurrentReal();
    ph_crrent_lpf += LPF_COEFF * (ph_current_rt - ph_crrent_lpf);

    // 3. Speed calculation
    speed_encoder_update();   // accumulates encoder counts with wrap handling
    diff_encoder_value = encoder_value - last_encoder_value;
    diff_encoder_value_lpf += LPF_COEFF_SPEED * (diff_encoder_value - diff_encoder_value_lpf);
    motor_rpm = (diff_encoder_value_lpf / 16383.0f) * 336000;

    // 4. Input voltage (low-pass filtered)
    vol_input = (adc_val_ch4 * 330 * 6.4545f) / 4095;  // divide string: 330 → 3.3V ref, 6.45 → R ratio
    vol_lpf += LPF_COEFF * (vol_input - vol_lpf);

    // 5. OVP check
    if (vol_lpf > 1800) {  // >18V
        over_vol_flag = 1;
        error_code |= ERR_OVER_VOLTAGE;
        MotorDriverSetMode(MDRV_MODE_OFF);
    }
}
```

### Low-Pass Filter Implementation

All filtered values use a first-order IIR (infinite impulse response) filter:

```c
// Generic form:
output += (1.0f / (1.0f + 1.0f/(2π × T × fc))) × (input - output)

// For ph_crrent_lpf: T=0.0002s (5kHz sample), fc=2Hz
coeff = 1/(1 + 1/(2π × 0.0002 × 2)) = 1/(1 + 397.9) ≈ 0.00251
```

This is effectively a very low-frequency cutoff (2 Hz) for current display. The control loop
uses higher-bandwidth current values directly.

---

## 5.7 Encoder Path Detail

The encoder value flows through two distinct accumulators:

### `speed_encoder_value_t` (for velocity calculation)
Used in `Loop_Control()` to compute RPM. Accumulates counts with wrap-around detection:
```c
// encoder.c
if (angle_new < last && last > 12384 && angle_new < 4000) {
    // forward wrap (0 → 16383)
    encoder += (16383 - last) + angle_new;
}
else if (angle_new > last && last < 4000 && angle_new > 12384) {
    // reverse wrap (16383 → 0)
    encoder -= (16383 - angle_new) + last;
}
else {
    encoder += (angle_new - last);  // normal increment
}
```

### `mechanical_angle` (for position control)
Computed in `Loop_Control()` using a simple turn counter. This is simpler but
potentially less accurate if the motor spins very fast.

### `encoder_value_t` (for SmartKnob / dial mode)
Accumulated in `encoder_update()`, called from the smartknob code. Same wrap logic
but also provides "up/down" click events (changes of >1200 encoder counts between updates).

---

## 5.8 PID Update Path

After `Loop_Control()`, the PID is computed (11 interrupts total):

```
speed_pid():
    pid_ctrl_speed_t.input = motor_rpm
    pid_ctrl_speed_t.setpoint = (float)speed_point / 100.0f  (set via CAN/I2C)
    PIDCompute(&pid_ctrl_speed_t)
    MotorDriverSetCurrentReal(pid_ctrl_speed_t.output)

pos_pid():
    pid_ctrl_pos_t.input = mechanical_angle
    pid_ctrl_pos_t.setpoint = (float)pos_point / 100.0f
    PIDCompute(&pid_ctrl_pos_t)
    MotorDriverSetCurrentReal(pid_ctrl_pos_t.output)
```

`MotorDriverSetCurrentReal(mA)`:
```c
void MotorDriverSetCurrentReal(float32_t phase_current) {
    iq_curr_pi_target = phase_current * 1.25f;  // mA → ADC units
}
```

The 1.25 factor converts milliamps to the ADC-units scale used by the current PI.

---

## 5.9 CAN Command Path

CAN messages are received in `HAL_FDCAN_RxFifo0Callback()` (interrupt context):

```
CAN RX interrupt
└── HAL_FDCAN_RxFifo0Callback()
    ├── HAL_FDCAN_GetRxMessage() → rx_header, rx_data[8]
    ├── cmd_id  = (rx_header.Identifier >> 24) & 0xFF
    ├── cmd_para = (rx_header.Identifier >> 16) & 0xFF
    ├── option  = (rx_header.Identifier >> 8) & 0xFFFF
    └── switch(cmd_id) → handle command, build response
        └── FDCAN1_Send_Msg() → send feedback frame
```

All CAN processing happens in interrupt context. Keep handlers brief — no floating point
calculations longer than a few μs.

---

## 5.10 I2C Command Path

I2C uses LL driver interrupt-based slave mode:

```
I2C1_EV_IRQHandler() [i2c_ex.c]
├── ADDR match → start RX (write) or TX (read)
├── RXNE → Slave_Reception_Callback() → buffer byte in aReceiveBuffer[]
└── STOP → Slave_Complete_Callback() [in main.c]
    └── parse rx_data[0] (register address), rx_data[1..] (data)
        └── act on register:
            0x00–0x0F  → control registers
            0x40–0x43  → speed setpoint
            0x80–0x83  → position setpoint
            0xB0–0xB3  → current setpoint
            ...
```

The `Slave_Complete_Callback()` in `main.c` is the central I2C register handler. Both read
and write are handled here (for reads, `i2c1_set_send_data()` is called to pre-load the
TX buffer before the next read transaction).

---

## 5.11 Main Loop (LoopMysys)

The main loop runs with lower priority than the ISR. It handles:

1. **I2C watchdog** — detects I2C bus hang and re-initializes
2. **Flash write-back** — serializes parameter changes to flash (deferred, not in ISR)
3. **CAN re-init** — applies baud rate changes safely outside ISR
4. **Button processing** — cycles display mode, long-press changes motor mode
5. **OLED update** — dispatches to the active display mode
6. **WS2812 update** — `ws2812_flash()` handles LED animation
7. **Status heartbeat** — toggles `status_flag` and `running_index` every 1 second

The key design: motor control is entirely ISR-driven. The main loop is just UI and
housekeeping. If the main loop is temporarily stuck (e.g., writing to flash takes ~10 ms),
the FOC continues uninterrupted.

---

## 5.12 SmartKnob Pattern Reference

The SmartKnob code (`smart_knob.c`) is adapted from Scott Bezek's open-source haptic knob
project (Apache 2.0). The firmware-level adaptation:

1. Replaces the original C++ FOC library calls with direct `MotorDriverSetCurrentReal()`
2. Uses the RollerCAN's encoder accumulator (`encoder_value_t`) for position tracking
3. Adds configurable detent count, position range, snap strength, and endstop strength
4. Exposes parameters via CAN `MODE_DIAL` commands

Original SmartKnob: https://github.com/scottbez1/smartknob

The key functions:
- `init_smart_knob()` — resets detent state from current position
- `handle_smart_knob()` — called in PID slot, computes restoring torque
- `knob_pid()` — PD controller for detent centering

---

## 5.13 Firmware Mode State Machine

```
SYS_STANDBY  ──[CMD 3 / I2C reg 0x00=1]──►  SYS_RUNNING
     ▲                                              │
     │        [CMD 4 / I2C reg 0x00=0]             │
     └──────────────────────────────────────────────┘
     
     ▲         [OVP cleared]
     └── SYS_ERROR ◄─────[OVP triggered / stall unrecoverable]
```

Motor modes (independent of sys_status):
```
MODE_SPEED (1) ←→ MODE_POS (2) ←→ MODE_CURRENT (3) ←→ MODE_DIAL (4)
     │                  │
     ▼                  ▼
MODE_SPEED_ERR_PROTECT    MODE_POS_ERR_PROTECT
     │                  │
     └── auto-recover (up to err_recover_try_max=5 times) ──► ERR_STALLED
```
