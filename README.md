# RollerCAN FOC — Research Notes

> **Focus: smartknob-style haptics + torque amplification for hand-mounted direct-drive applications**

Deep-dive research on Field-Oriented Control as implemented in the **M5Stack Unit-RollerCAN**
module. Intended for engineers who want to understand the hardware, modify the open-source
firmware, and build applications on top of the CAN/I2C interface.

Chapters 11–12 specifically target wearable haptic applications: implementing virtual detents,
end stops, and texture rendering in firmware (Ch. 11), and selecting/sizing speed reducers to
amplify the motor's torque for direct-drive hand interaction (Ch. 12).

---

## Hardware Specifications

| Item | Detail |
|------|--------|
| MCU | STM32G431CBU6 (Cortex-M4, 170 MHz, 128 KB Flash, 32 KB SRAM) |
| Motor | D3504 200KV BLDC (7-pole-pair) |
| Gate driver | Texas Instruments DRV8311HRRWR |
| Encoder | Infineon TLI5012BE1000 (SSC/SPI, 14-bit, 16384 counts/rev) |
| Communication | FDCAN (up to 1 Mbit/s) + I2C slave (addr 0x64) |
| Power input | 7–17 V DC |
| Continuous current | 0.5 A |
| Peak current | 1.0 A burst |
| Firmware repo | https://github.com/m5stack/M5Unit-RollerCAN-Internal-FW |
| M5Stack docs | https://docs.m5stack.com/en/unit/Unit-RollerCAN |

---

## Table of Contents

| # | Chapter | Topic |
|---|---------|-------|
| — | [OUTLINE.md](research/OUTLINE.md) | Reading guide & chapter summaries |
| 1 | [01-bldc-fundamentals.md](research/01-bldc-fundamentals.md) | BLDC motor physics |
| 2 | [02-foc-theory.md](research/02-foc-theory.md) | FOC math: Clarke, Park, SVM |
| 3 | [03-three-loop-control.md](research/03-three-loop-control.md) | Current / velocity / position cascade |
| 4 | [04-hardware-overview.md](research/04-hardware-overview.md) | STM32G431, DRV8311, TLI5012B |
| 5 | [05-firmware-architecture.md](research/05-firmware-architecture.md) | Repo walk-through & ISR flow |
| 6 | [06-can-i2c-protocols.md](research/06-can-i2c-protocols.md) | Full protocol reference |
| 7 | [07-pid-implementation.md](research/07-pid-implementation.md) | PID library & embedded tuning |
| 8 | [08-editing-the-firmware.md](research/08-editing-the-firmware.md) | Toolchain, flashing, hacking |
| 9 | [09-advanced-topics.md](research/09-advanced-topics.md) | Field weakening, cogging, thermal |
| 10 | [10-practical-examples.md](research/10-practical-examples.md) | Real code examples |
| 11 | [11-haptic-design.md](research/11-haptic-design.md) | Smartknob-style haptics: detents, end stops, texture |
| 12 | [12-torque-amplification.md](research/12-torque-amplification.md) | Speed reducers for direct-drive hand interaction |

---

## Quick Start

```bash
git clone https://github.com/yuxiangcheng2002/rollercan-foc.git
cd rollercan-foc/research
cat OUTLINE.md          # start here
```

Recommended reading order for someone new to FOC:
**01 → 02 → 03 → 04 → 05 → 06** (then 07–10 as needed).

If you already know FOC theory, jump straight to **04 → 05 → 06**.

For haptic application development: **03 → 05 → 09 → 11 → 12**.

---

## License Notes

- Research notes: MIT (original analysis)
- `M5Unit-RollerCAN-Internal-FW`: MIT (M5Stack)
- `smartknob` patterns referenced: Apache 2.0 (Scott Bezek)
- `PID_Controller` library: GPLv3 (Brett Beauregard / Trent Cleghorn)
- `u8g2`: BSD 2-clause
