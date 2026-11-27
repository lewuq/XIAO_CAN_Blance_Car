# XIAO CAN Balance Car — STM32F103 motor driver

**English** · [简体中文](README_CN.md)

This repository contains STM32CubeIDE firmware for the single-axis BLDC driver used with the XIAO CAN Balance Car. The board uses an **STM32F103C6T6**, a **DRV8313** three-phase driver, and an **AS5600** magnetic encoder.

The driver accepts motion commands over **1 Mbit/s Classical CAN** and supports configuration over CAN or a **115200 baud, 8N1 UART** console. Boards sharing a CAN bus use distinct node IDs. Motion modes include voltage-based torque, velocity, position, and ratchet.

## 1. Hardware

| Item | Part | Notes |
|------|------|-------|
| MCU | STM32F103C6T6 | 32 KB flash, 10 KB RAM, 64 MHz from HSI/2 x16 PLL |
| Gate driver | DRV8313PWPR | 3 half bridges, EN1/2/3 tied to `DRV_EN` |
| Encoder | AS5600 | 12-bit magnetic, I2C address 0x36 |
| CAN transceiver | TJA1050 | 1 Mbit/s, 120 R termination on board |
| Supply | 12 V motor, 3.3 V logic | `MOTOR_VOLTAGE_LIMIT` default 6.9 V |

### Pin map

| Pin | Signal | Function |
|-----|--------|----------|
| PA0 | TIM2_CH1 | DRV8313 IN1 |
| PA1 | TIM2_CH2 | DRV8313 IN2 |
| PA2 | TIM2_CH3 | DRV8313 IN3 |
| PA3 | KEY | user button, input with pull-up, active low |
| PA4 | DRV_EN | DRV8313 enable (EN1/EN2/EN3), active high |
| PA9 | USART1_TX | console TX |
| PA10 | USART1_RX | console RX |
| PA11 | CAN_RX | TJA1050 RXD |
| PA12 | CAN_TX | TJA1050 TXD |
| PA13 | SWDIO | debug |
| PA14 | SWCLK | debug |
| PB6 | I2C_SCL | soft I2C to AS5600 |
| PB7 | I2C_SDA | soft I2C to AS5600 |
| PC13 | LED | status LED, active low |

### Clocks and timings

* SYSCLK 64 MHz (HSI/2 = 4 MHz, PLL x16), AHB 64 MHz, APB1 32 MHz, APB2 64 MHz.
* TIM2: PSC = 0, ARR = 1280 -> **49.96 kHz** PWM, centre-aligned commutation is
  not used, three channels in PWM1 mode.
* The control loop targets a 1 ms tick. Velocity and PI use actual elapsed
  time. FOC updates after each encoder sample.

* CAN: prescaler 2, BS1 = 11 TQ, BS2 = 4 TQ, SJW = 1 TQ -> 16 TQ -> **1 Mbit/s**,
  NART enabled (a failed frame never blocks the mailbox), ABOM enabled.
* UART console: 115200 8N1, interrupt-driven RX (256 bytes) and TX (512 bytes).

---

## 2. Directory layout

```text
CAN_BLDC_Driver/
|-- Core/
|   |-- Inc/            main.h, gpio.h, tim.h, can.h, usart.h, i2c.h,
|   |                   stm32f1xx_hal_conf.h, stm32f1xx_it.h
|   |-- Src/            main.c, gpio.c, tim.c, can.c, usart.c, i2c.c,
|   |                   stm32f1xx_hal_msp.c, stm32f1xx_it.c,
|   |                   system_stm32f1xx.c, syscalls.c, sysmem.c
|   `-- Startup/        startup_stm32f103c6tx.s
|-- Drivers/            CMSIS + STM32F1xx_HAL_Driver (unmodified vendor code)
|-- User/
|   |-- FOC/            foc_utils, FOCMotor, BLDCMotor  (modulation + state)
|   |-- Encoder/        MagneticSensor                  (AS5600 driver)
|   |-- MotorDriver/    drv8313                         (PWM / enable BSP)
|   |-- Communication/  can_protocol                    (CAN framing, node ID)
|   |-- Storage/        FlashStorage                    (parameter blocks)
|   `-- Application/    motor_app, calibration, safety, app_config, app_types
|-- CAN_BLDC_Driver.ioc  CubeMX pin/peripheral description (reference only)
|-- STM32F103C6TX_FLASH.ld
|-- README.md, README_CN.md
```

Layering rule: `Application` may call `FOC` / `Encoder` / `MotorDriver` /
`Communication` / `Storage`; the lower layers never call back into
`Application` except through the small APIs declared in `motor_app.h`.

---

## 3. Build with STM32CubeIDE

1. Clone or download this repository.
2. In STM32CubeIDE, open **File → Import → General → Existing Projects into Workspace** and select the repository root.
3. Import the `CAN_BLDC_Driver` project. Select **Debug** and choose **Project → Build Project**.
4. Find the generated ELF in `Debug/`. The ELF name follows the imported project name.

Use the `STM32F103x6` device define and the project’s `-Os` optimisation setting. The linker script [STM32F103C6TX_FLASH.ld](STM32F103C6TX_FLASH.ld) limits the application to 30 KiB and reserves the last two Flash pages for settings.

[CAN_BLDC_Driver.ioc](CAN_BLDC_Driver.ioc) records the peripheral and pin configuration. Use the checked-in BSP and application sources when building the firmware.

## 4. First start-up

1. Power the board with the motor disconnected and open the console
   (115200 8N1, CR/LF). Use `INFO` to check the node ID and pole-pair count.
2. Power down before connecting the motor. With the rotor free to move,
   power up and run `CAL`. Wait for `CAL: OK`. Successful alignment saves the
   sensor direction and electrical zero automatically.
3. `MODE` selects a mode while the bridge is disabled. `EN 1` enables the
   selected mode. `T 1.5`, `V 20`, `P 1.57` and `R 1.57` select and enable their
   respective modes with the supplied targets.

The power stage is always **disabled after reset**, whatever the stored
default mode is.

---

## 5. Operating modes

| Value | Mode | Target unit | Behaviour |
|-------|------|-------------|-----------|
| 0 | `DISABLED` | - | q voltage forced to 0, bridge disabled |
| 1 | `TORQUE` | volt | `voltage.q = target`, direct torque control |
| 2 | `VELOCITY` | rad/s | PI on shaft velocity (anti-windup) |
| 3 | `POSITION` | rad | P on angle -> velocity command -> velocity PI |
| 4 | `RATCHET` | rad | spring-damper detent every `ratchet_step` |

`MOTOR_MODE_VELOCITY_OPEN` / `POSITION_OPEN` exist in `app_types.h` for future
open-loop variants but are not reachable from the console or CAN.

All motion modes require a valid calibration and a healthy AS5600. The
torque command specifies q-axis voltage in volts.

---

## 6. UART console

Case insensitive, parameters separated by spaces, terminated by CR or LF.
Backspace is handled.

| Command | Description |
|---------|-------------|
| `HELP` / `?` | command list |
| `INFO` | firmware, node id, poles, calibration, limits, gains, flash status |
| `STATUS` | mode, enable, fault, status word, angle, velocity, target, uq |
| `MODE <0-4>` | select a mode while output is disabled (`OFF/TORQUE/VELOCITY/POSITION/RATCHET` also accepted) |
| `EN <0\|1>` | enable / disable the power stage |
| `T <volt>` | torque mode, target voltage |
| `V <rad/s>` | velocity mode, target speed |
| `P <rad>` | position mode, target angle |
| `R <rad>` | ratchet mode, move the detent grid to an angle |
| `STOP` | stop and latch the bridge off until `CLR` |
| `CAL` | run the interruptible alignment routine |
| `ZERO` | set the current angle as zero while output is disabled |
| `CLR` | clear latched faults |
| `SAVE` | write parameters and device config to flash |
| `DEFAULTS` | stop and write factory defaults to Flash |
| `ID <1-127> [SAVE]` | change the CAN node id |
| `ID?` | print the node id |
| `POLE <n> [SAVE]` | set the number of pole pairs (1..64) |
| `LIMIT <volt> <rad/s> [SAVE]` | voltage / velocity limits |
| `GAIN <kp> <ki> <pos_kp> [SAVE]` | velocity PI and position P gains |
| `RATCHET <deg> <stiffness> <damping> [SAVE]` | ratchet geometry and spring |
| `REBOOT` | `NVIC_SystemReset()` |

The KEY button (PA3) mirrors `STOP` on a short press and `CAL` when held for
three seconds.

### LED (PC13)

| Pattern | Meaning |
|---------|---------|
| solid on | bridge enabled |
| 500 ms blink | idle heartbeat (disabled) |
| 100 ms blink | latched fault |

---

## 7. CAN protocol

Classic (11-bit) identifiers, 8-byte data frames, little endian payload,
`MOTOR_VOLTAGE_LIMIT` etc. taken from `app_config.h`.

| ID range | Direction | Purpose |
|----------|-----------|---------|
| `0x000` | host -> all | latched broadcast stop |
| `0x100` / `0x200` | host -> nodes | legacy SimpleFOC torque broadcast (nodes 1-4 / 5-8), only if `legacy_enable` is set |
| `0x300 + node` | host -> node | command frame |
| `0x400 + node` | node -> host | periodic feedback (every 10 ms) |
| `0x100 + node` (1–8) | node -> host | legacy feedback (every 2 ms when enabled) |
| `0x500 + node` | both | configuration request / acknowledge |

Command and configuration frames use the checksum
d[0] ^ d[1] ^ d[2] ^ d[4] ^ d[5] ^ d[6] ^ d[7], stored in d[3].
A command with a bad checksum is dropped. Configuration requests receive
CAN_ACK_BAD_CHECKSUM.

### 7.1 Command frame, `0x300 + node` (100 Hz typical)

| Byte | Content |
|------|---------|
| 0 | mode (0..4) |
| 1 | flags: 0x01 enable, 0x02 save, 0x04 clear fault, 0x08 calibrate, 0x10 zero |
| 2 | sequence number, echoed in the feedback frame |
| 3 | checksum |
| 4..7 | `float32` target, unit depends on the mode |

The first motion command must set the enable flag. Accepted CAN motion
commands feed the 500 ms command watchdog. On timeout the node enters
DISABLED, zeroes q voltage, switches off the bridge and sets STATUS_OFFLINE.
A fresh valid enable command can restart motion. Use mode 0 with the SAVE
flag to stop and save. SET_MODE selects a mode without energising the bridge.

### 7.2 Feedback frame, `0x400 + node` (every 10 ms)

| Byte | Content |
|------|---------|
| 0 | current mode |
| 1 | status bits: 0x01 enabled, 0x02 calibrated, 0x04 fault, 0x08 offline, 0x10 moving, 0x20 sensor OK, 0x40 calibrating |
| 2 | fault bits: 0x01 sensor, 0x02 driver, 0x04 overcurrent, 0x08 stall, 0x10 reserved, 0x20 calibration, 0x40 overvoltage, 0x80 latched stop |
| 3 | last accepted sequence number |
| 4..5 | angle, `int16`, 0.01 rad, saturates at the signed limits |
| 6..7 | velocity, `int16`, 0.1 rad/s |

### 7.3 Configuration frame, `0x500 + node`

Request and acknowledge share the same identifier.

| Byte | Request | Acknowledge |
|------|---------|-------------|
| 0 | command | `command \| 0x80` |
| 1 | argument 0 | status (0 = OK) |
| 2 | argument 1 | echoed value |
| 3 | checksum | checksum |
| 4..7 | argument payload | 0 |

| Command | Code | Arguments |
|---------|------|-----------|
| `SET_ID` | 0x01 | `d[1]` = new id (1..127), `d[2]` = 1 to persist |
| `SET_MODE` | 0x02 | `d[1]` = mode, `d[2]` = 1 to persist |
| `SAVE` | 0x03 | none |
| `FACTORY_RESET` | 0x04 | none, reboots after 100 ms |
| `REBOOT` | 0x05 | none, reboots after 100 ms |
| `SET_LIMITS` | 0x06 | `u16 d[1..2]` = voltage × 100, `u16 d[4..5]` = speed × 10, `d[6]` = 1 to persist |
| `SET_GAINS` | 0x07 | `s16 d[1..2]` = kp x 100, `s16 d[4..5]` = ki x 10, `d[6]` = pos_kp × 10, `d[7]` = 1 to persist |
| `SET_RATCHET` | 0x08 | `u16 d[1..2]` = step x 1000 rad, `u16 d[4..5]` = stiffness x 100, `d[6]` = damping × 100, `d[7]` = 1 to persist |
| `ZERO` | 0x09 | none |
| `CALIBRATE` | 0x0A | `d[1] = 0x5A`, `d[2] = 0xA5` as a safety key |
| `CLEAR_FAULT` | 0x0B | none |
| `SET_POLES` | 0x0C | `d[1]` = pole pairs (1..64), `d[2]` = 1 to persist |

Acknowledge status: 0 OK, 1 bad id, 2 bad checksum, 3 bad argument,
4 Flash failure, 5 busy or interlocked.

### 7.4 Re-addressing a node

```text
Host → 0x501  01 05 01 05 00 00 00 00   SET_ID to 5, persist
Node → 0x501  81 00 05 84 00 00 00 00   ACK on the previous address
```

On success the firmware switches address and sends the acknowledge on the
old address. A failed persistent write leaves the old address active.

### 7.5 Legacy compatibility

With legacy_enable set (the default), a node 1–8 accepts a signed 16-bit
voltage command in millivolts from 0x100 or 0x200. Its byte offset is
2 * ((node ID - 1) % 4). It also sends eight bytes on 0x100 + node ID every
2 ms when the bus permits. Bytes 0–3 carry signed cumulative angle x 1000,
bytes 4–5 carry signed velocity x 10, and bytes 6–7 are zero.

---

## 8. Flash layout

| Region | Address | Size | Content |
|--------|---------|------|---------|
| Application | 0x08000000 | 30 KiB | firmware |
| Settings journal | 0x08007800, 0x08007C00 | two 1 KiB pages | committed motor parameters and node settings |

Settings are written only with the bridge disabled. A validity marker and
checksum protect each record. A torn write leaves the previous committed
record available. After upgrading from 1.0, the driver retains the old node
ID and tuning and requires CAL to compute a new electrical zero. Use
page-level erase when upgrading if the old settings must be retained.

---

## 9. Safety

* Every motion mode requires calibration and valid encoder data. Alignment
  runs with the bridge at no more than 60% of the configured voltage limit.
  The CAN bus, serial console and local button can stop it while active.
* A hardware fault handler drops DRV_EN. The independent watchdog restarts
  a stalled MCU, and its reset latches the bridge off until CLR.
* STOP, a short button press and CAN ID 0x000 latch a stop. Use CLR or
  CAN_CFG_CLEAR_FAULT to release it, then send a fresh motion command.
  EN 0 and mode 0 issue a normal stop.
* AS5600 checks include I2C line state, magnet status and raw angle. Invalid
  samples suppress modulation and 50 ms without valid samples latches a fault.
* Voltages are limited to 0.5 V through Vbus/sqrt(3), about 6.93 V at 12 V.
  The configurable speed limit is 1–400 rad/s. This board uses voltage control.
  The driver, overcurrent, and overvoltage fault bits are reserved in firmware.

## 10. Tuning notes

* `MOTOR_POLE_PAIRS_DEFAULT` is 7 for the 2804 gimbal motor; check `POLE` if
  the electrical angle looks wrong (the motor will vibrate instead of turn).
* Velocity loop: raise `kp` until the response is crisp, then `ki` until the
  steady-state error disappears.  Defaults 0.30 / 12.0 suit a 2804 + 6.9 V
  limit.
* Position loop: `pos_kp` is a P gain on angle that produces a velocity
  command, so 3..8 rad/s per rad is a sensible range.
* Ratchet: `stiffness` (V/rad) and `damping` (V/(rad/s)) drive a virtual
  detent; 4.0 / 0.04 with a 15 degree step feels like a mechanical ratchet.
* `APP_VEL_LPF_ALPHA` (0.25) trades noise against phase lag in the velocity
  estimate.

## License and references

See [LICENSE](LICENSE) for GPL-3.0 and [NOTICE.md](NOTICE.md) for source attribution.

- [Upstream STM32 FOC firmware and CAN protocol](https://github.com/Skythinker616/foc-wheel-legged-robot/tree/master/stm32-foc)
- [SimpleFOC103 hardware project](https://oshwhub.com/skythinker/simplefoc103)
