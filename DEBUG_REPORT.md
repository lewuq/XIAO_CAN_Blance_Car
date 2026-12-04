# STM32F103C6T6 BLDC Driver — Bench Flashing & Debugging Technical Report (English)

| Item | Value |
|---|---|
| Project path | `D:\XIAO_test\MFSZ26\f103_demo` |
| Target | CAN_BLDC_Driver v1.1.0 (2804 gimbal BLDC motor driver) |
| Report scope | Hardware ID · flash verification · fault isolation · closed-loop tuning |
| Date | 2026-12-04 (on-site session) |
| Related files | `README.md`, `README_CN.md` (this report is standalone and is **not** merged into the READMEs) |
| Verdict | **PASS with reservations** — sensor chain is healthy; `FAULT_SENSOR` was caused by an over-strict firmware check (fixed); motor is calibrated and runs in stable closed loop (10–60 rad/s). Two further mode-related defects were isolated but **not fixed** (position target clipping, ratchet output not limited) — see §15 |

---

## 1. Executive Summary

The earlier bench report (`STM32F103_台架调试报告_2026-12-04.pdf`) concluded: "probe cannot read chip ID, no command responses over UART, nothing flashed". Two of those conclusions are refuted here, and the real causes are identified:

1. **The chip reads fine**: `DEV_ID = 0x412` → **STM32F103C6T6** (32 KB Flash / 10 KB RAM), target voltage 3.27 V. The 0.09 V in the PDF was a probe/wiring fault, not a chip fault.
2. **No UART responses because the on-board image was not this project's firmware**: the on-board image differed from `Debug\2804_reference_soure.elf` in 27 204 / 27 980 bytes. After flashing this project, `INFO/STATUS/HELP` all answer correctly.
3. The true cause of `FAULT_SENSOR (0x01)` is **not** "AS5600 does not respond", but that the AS5600 status bit **ML (weak magnetic field) is treated as a hard fault** by the check `(status & 0x38) == 0x20`.
4. Two additional firmware defects were found and fixed: **(a)** the sensor validity check; **(b)** the custom `printf` ignored `.precision`.
5. `CAL` passed on the first attempt. Closed loop is stable from 10–60 rad/s. The low-speed oscillation was traced to **loop gain ~10× too high plus integral windup**, and is resolved by `kp=0.03 / ki=0.5` (persisted with `SAVE`).
6. **Second round (modes 3/4)**: `MotorApp_ApplyCommand()` clips position/ratchet targets to ±1000 rad while `shaft_angle` is unbounded; once the shaft has accumulated >1000 rad (≈159 turns) any position command becomes a full-speed runaway (`ZERO` is a temporary workaround). Ratchet static error follows `0.18 V ÷ k` (0.18 V = measured stiction); the default `k=4` skips two detents in ~10 % of steps, and `RATCHET 15 3.0 0.04` measured best. Neither defect has been fixed yet — see §15.8.

---

## 2. Hardware and Toolchain

### 2.1 MCU identification

Confirmed independently with pyOCD 0.44.0 and OpenOCD 0.12.0:

| Item | Reading |
|---|---|
| `DBGMCU_IDCODE` | `0x10006412` |
| `DEV_ID` | **`0x412`** → STM32F103C6T6 |
| Core | Cortex-M3 r1p1 |
| Flash | 32 KiB (`flash size = 32 KiB`) |
| SRAM | 10 KiB |
| 96-bit UID | `[redacted]` |
| Target voltage | 3.2739 V – 3.2777 V (multiple samples) |
| RDP (read protection) | `0x5AA5` (unprotected) |
| WRP (write protection) | `0xFFFF` (none) |
| Vector table | `SP = 0x20002800`, `Reset = 0x080018DD` (original ELF) |
| `RCC_CR` | `0x03035983` (HSE 8 MHz + PLL locked, SYSCLK 64 MHz) |

### 2.2 Debug probes (with serial numbers)

| Probe | VID:PID | Serial number | Firmware | Usability here |
|---|---|---|---|---|
| ST-LINK/V2 (used) | `0483:3748` | **`[redacted]`** | **V2J37S7** (API v2) | ✅ SWD OK: reads IDCODE, flashes, debugs |
| MuseLab DAPLink (on board) | `0D28:0204` | `[redacted]` | — | ❌ SWD `No ACK`; usable only as USB-CDC UART (COM25) |
| ST-LINK/V2 (used by the PDF report) | `0483:3748` | `…413836` | V2J48S7 | ❌ `VTref = 0.09 V` at the time → declared unusable |

> Important: the probe used by the PDF report is **not** the one used here, and its `VTref = 0.09 V` proves the target was unpowered or the SWD wiring was open. That was a wiring/power issue, not a chip issue.

### 2.3 Software versions

| Tool | Version / path |
|---|---|
| pyOCD | 0.44.0 (Python 3.13: `%USERPROFILE%\AppData\Local\Microsoft\WindowsApps\python3.13.exe`) |
| OpenOCD | 0.12.0 (config: `%TEMP%\f103_ocd.cfg`) |
| arm-none-eabi-gcc | 14.3.rel1 (`C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins\…gnu-tools-for-stm32.14.3.rel1…\tools\bin`) |
| make | 2.2.200 (CubeIDE bundled `com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.200…`) |
| arm-none-eabi-gdb | same gcc toolchain directory |
| pyserial | 3.5 (scripted COM25 tests) |
| PyMuPDF (PDF reading only) | PlatformIO penv Python 3.11.7 |

OpenOCD launch (absolute paths + `source [find …]` are mandatory on Windows):

```powershell
openocd -f %USERPROFILE%/AppData/Local/Temp/f103_ocd.cfg -f target/stm32f1x.cfg
# f103_ocd.cfg:
#   source [find interface/stlink.cfg]
#   transport select hla_swd
#   adapter speed 1000
```

---

## 3. Pre-Flash State Capture (backup first, overwrite later)

### 3.1 On-board image differed from the reference ELF

| Item | On-board image | `Debug\2804_reference_soure.elf` |
|---|---|---|
| Reset vector | `0x08006539` | `0x080018DD` |
| Byte-level difference | — | **27 204 / 27 980 bytes differ** |
| UART behaviour | periodic 4-column float telemetry, no command replies | boot banner + `INFO/STATUS/HELP` command set |

→ Real cause of the PDF's "COM25 receives data but commands get no reply": **a completely different firmware was running on the board** (a foreign telemetry stream), not a communication fault.

### 3.2 Backups (full 32 KiB dumps)

| File | Size | SHA-256 |
|---|---|---|
| `backup\onboard_pre_flash_2026-12-04.bin` | 32 768 B | `24A0A6B6A83D3DD327AB0A702C6F2824C259E8D24FB6682B65A7B5F700E87B5A` |
| `backup\onboard_post_flash_2026-12-04.bin` | 32 768 B | `9EE69416697BD14FD772DAFD07423C136249D683F6BE8A42D2A92021B3E56DA7` |
| `backup\onboard_after_fix_cal_2026-12-04.bin` | 32 768 B | `B410129DA8B929F9C2E751E529623BB17B2E9102F23635E4A8EEB0EA4D91DFE5` |

---

## 4. First Flash (original ELF)

| Stage | Output |
|---|---|
| Erase span | `Warn : Adding extra erase range, 0x08006d4c .. 0x08006fff` |
| Write | `wrote 27980 bytes … in 1.810893s (15.089 KiB/s)` |
| Verify | `verified 27980 bytes in 0.461769s (59.173 KiB/s)` |
| Independent read-back | whole-flash SHA-256 `9EE69416…E87B5A` — **0 bytes differ** from the ELF |
| Parameter page | legacy `FCLB` record at `0x08007C00` untouched (erase stopped at `0x08006FFF`) |

Only the program pages were erased; the two parameter pages (`0x08007800`, `0x08007C00`) were deliberately preserved to keep the on-board calibration data.

---

## 5. UART Verification (COM25 / 115200 8N1)

Immediately after flashing, replies are correct:

```
CAN_BLDC_Driver v1.1.0
node=1 poles=7 cal=0
CAN_BLDC_Driver ready, type HELP
```

`INFO`, `STATUS` and `HELP` all respond.

---

## 6. Fault Isolation: `fault=0x01 (FAULT_SENSOR)`

### 6.1 Symptom

```
mode=0 en=0 fault=0x01 st=0x04
sensor=0
```

`MagneticSensor_Update()` returns `-1`, so `fault = 0x01 (FAULT_SENSOR)`.

### 6.2 Electrical check: the I²C physical layer is fine

| Check | Result |
|---|---|
| SCL (PB6) / SDA (PB7) levels | both high (pull-ups present) |
| `GPIOB->CRL` | `0x77484444` (PB6/PB7 = open-drain output, 50 MHz) |
| `RCC->APB2ENR` | `0x401D` (GPIOB clock enabled) |
| AS5600 slave address | `0x36` (matches firmware) |

### 6.3 GDB dissection of the I²C transaction (decisive evidence)

Breakpoints on exit of `i2c_write_byte()` and `I2C_Soft_Read()`:

```
i2c_write_byte(0x6C)  → returns 0        ← address byte ACKed
i2c_write_byte(0x0B)  → returns 0        ← register pointer written
I2C_Soft_Read(0x36,0x0B,…,3) → returns 0 ← whole frame read OK
bytes read back: 0x33  0x09  0xEB        ← status 0x33, raw angle 0x09EB
```

Two consecutive samples were identical (`raw=0x09EB`, stable) — i.e. **the AS5600 is online, ACKing, and reading consistently**, the opposite of "sensor does not respond".

### 6.4 Root cause

Status register `0x0B` = **`0x33`**, bit by bit:

| Bit | Name | Value | Meaning |
|---|---|---|---|
| bit5 | MD | **1** | magnet detected ✅ |
| bit4 | ML | **1** | magnetic field too weak (large air gap) ⚠ |
| bit3 | MH | 0 | field not too strong ✅ |

Firmware check:

```c
((sample[0] & (AS5600_MAGNET_PRESENT | AS5600_MAGNET_RANGE)) != AS5600_MAGNET_PRESENT)
// equivalent to (status & 0x38) == 0x20 → requires MD=1 and ML=0 and MH=0
```

`ML=1` alone invalidates the sample → `return -1` → `sensor_ok=0` → `fault=0x01`.
**Neither the motor nor the sensor is faulty; the check is over-strict.**

---

## 7. Manual-Rotation Observation (sensor tracking proof)

Bypassing the firmware check with a breakpoint where `I2C_Soft_Read` returns inside `MagneticSensor_Update` (`0x0800563E`), raw AS5600 registers were read directly:

| Item | Observation |
|---|---|
| Sampling | GDB breakpoint + `uwTick` timestamps, ≈7 samples/s |
| Samples | 616 |
| I²C return code | always `r=0` (no dropped frames) |
| Status bits | `st=0x33` throughout |
| Start angle | `raw=0x0666` → 143.96° |
| Change | single step `0x0666 → 0x057D` = **−231 LSB = −20.3°** |
| End angle | `raw≈0x0580` → 123.75°, then stable (±1 LSB jitter) |
| Conclusion | angle follows the manual rotation and settles ⇒ **the magnet is properly mounted on the shaft and tracking works** |

> Side note: the breakpoint slowed the CPU ~40× (90 s wall clock advanced only 2.3 s of target time), so only one step was captured. Breakpoint sampling severely perturbs timing — all later measurements used UART `STATUS` polling instead.

---

## 8. Code Changes (2)

### 8.1 `User/Encoder/MagneticSensor.c` — sensor validity check

```diff
-#define AS5600_MAGNET_PRESENT   0x20u
-#define AS5600_MAGNET_RANGE     0x18u
+#define AS5600_MAGNET_PRESENT    0x20u
+#define AS5600_MAGNET_TOO_WEAK   0x10u
+#define AS5600_MAGNET_TOO_STRONG 0x08u

-    if ((I2C_Soft_Read(...) != 0) ||
-        ((sample[0] & (AS5600_MAGNET_PRESENT | AS5600_MAGNET_RANGE)) != AS5600_MAGNET_PRESENT))
-    {
-        return -1;
-    }
+    if (I2C_Soft_Read(...) != 0)                       { return -1; }
+    if ((sample[0] & AS5600_MAGNET_PRESENT) == 0u)     { return -1; }  /* magnet required */
+    if ((sample[0] & AS5600_MAGNET_TOO_STRONG) != 0u)  { return -1; }  /* too strong = fault */
+    magnet_too_weak = (sample[0] & AS5600_MAGNET_TOO_WEAK) ? 1u : 0u;  /* ML is diagnostic only */
```

A new global diagnostic flag `uint8_t magnet_too_weak;` is exported (watchable in a debugger, no protocol change).

### 8.2 `Core/Src/usart.c` — custom printf ignored `.precision`

Before the fix, `%.2f` / `%.3f` fell through to a literal echo (`limits U=%.2fV`). Precision parsing was added to the `%[flags][width][.precision][length]spec` parser:

```diff
         uint8_t  zero_pad = 0u;
         uint16_t width    = 0u;
+        uint8_t  precision = 3u;   /* printf default */
 …
             width = …; p++;
         }
+        /* optional ".digits", e.g. "%.2f" / "%6.1f" */
+        if (*p == '.') {
+            p++; precision = 0u;
+            while (*p >= '0' && *p <= '9') {
+                if (precision < 6u) precision = precision*10u + (*p - '0');
+                p++;
+            }
+            if (precision > 6u) precision = 6u;
+        }
 …
-            fmt_float(buf, &n, sizeof(buf), v, 3u);
+            fmt_float(buf, &n, sizeof(buf), v, precision);
```

---

## 9. Rebuild and Second Flash

Build (CubeIDE toolchain, incremental):

```powershell
$env:PATH = "<gcc-14.3.rel1>\tools\bin;<make>\tools\bin;" + $env:PATH
make -C Debug -j4 all
```

| Item | Value |
|---|---|
| Flags | `-mcpu=cortex-m3 -std=gnu11 -Os -Wall …` |
| text / data / bss | 28 056 / 36 / 2 984 |
| Flash usage | **28 092 B** (85.7 % of 32 KiB, 4 676 B free) |
| RAM usage | **3 020 B** (29.5 % of 10 KiB) |
| ELF SHA-256 | `BC42782F053ADE246B1E6610F6267220840FE651073A76814C0BDC8E58B9E79F` (1 019 324 B) |
| New reset vector | `0x08001939` (was `0x080018DD`; update any tooling that hardcodes it) |

Flash:

| Stage | Output |
|---|---|
| Erase span | `0x08006dbc .. 0x08006fff` (parameter pages still untouched) |
| Write | `wrote 28092 bytes … in 1.813378s (15.128 KiB/s)` |
| Verify | `verified 28092 bytes in 0.460334s (59.595 KiB/s)` |
| Whole-flash SHA-256 (incl. params) | `B410129DA8B929F9C2E751E529623BB17B2E9102F23635E4A8EEB0EA4D91DFE5` |
| Parameter pages SHA-256 | `D68086185165A4CA2812A8DE94A78C3997C90A35D4E3BF4A9840B782A263771E` |

Immediate effect after the fix:

```
--- STATUS ---
mode=0 en=0 fault=0x00 st=0x20
ang=3.128 vel=-0.000 tgt=0.000 uq=0.000
sensor=1 node=1

--- INFO ---
FW 1.1.0  node=1  poles=7  cal=0
limits U=6.90V V=200.0rad/s
gains kp=0.30 ki=12.0 pos=8.0
ratchet step=15.0deg k=4.00 d=0.04
flash params=0 config=0
```

- `fault`: `0x01` → `0x00`
- `st`: `0x04` → `0x20` (`STATUS_SENSOR_OK`)
- `sensor`: `0` → `1`
- Float printing restored (`6.90V`, `200.0rad/s`, `kp=0.30 ki=12.0`)

---

## 10. Re-Calibration (`CAL`)

`CAL` is a fully automatic alignment sequence (`calibration.c`):

1. `CAL_SETTLE` — 100 ms at standstill;
2. apply `voltage_sensor_align = 0.6 × 6.9 V ≈ 4.14 V` on the −90° electrical angle for 1 500 ms to align the rotor;
3. sample `zero_electric_angle`, apply 0° for 1 500 ms;
4. compute `travel = |Δθ| × pole_pairs` and require `π/2 ± 0.30 rad`;
5. on success store `sensor_direction`, `zero_electric_angle`, `sensor_offset`, **auto-save to Flash**, then `Motor_InitFOC()`.

Observed:

```
CAL: running, motor must spin freely
CAL: OK
```

Post-calibration: `cal=1`, `st=0x22` (`SENSOR_OK | CALIBRATED`), `flash params=1 config=1`.

---

## 11. Closed-Loop Test Results

### 11.1 Velocity mode (default gains `kp=0.30 / ki=12.0`)

| Target | vel mean | vel std | vel range | measured dθ/dt | `uq` saturated |
|---|---|---|---|---|---|
| 2 rad/s | 16.57 | 17.30 | −0.0 … 43.9 | 0.19 | 50 % |
| 5 rad/s | 12.70 | 17.49 | −0.1 … 44.4 | 0.79 | 100 % |
| 20 rad/s | 30.01 | 19.17 | −5.02 … 51.21 | 15.47 | 30 % |
| 60 rad/s | **59.47** | **2.81** | 54.11 … 64.38 | **59.98** | **0 %** |
| 120 rad/s | 59.49 | 2.10 | 55.75 … 62.30 | 59.97 | 100 % |

Interpretation:

- **60 rad/s is perfect** (59.98 measured, std 2.81, `uq` only 4.70 V unsaturated) ⇒ **FOC calibration (direction + zero electrical angle) is correct**.
- **120 rad/s is unreachable**: `uq` pinned at 6.9 V; the no-load ceiling is ≈60–66 rad/s (back-EMF limit). Not a fault.
- **Severe oscillation at low speed** (2 / 5 / 20 rad/s), yet the average `dθ/dt` is still close to target ⇒ not a sensor problem, a control-loop problem.

### 11.2 Open-loop torque mode (plant gain identification)

Constant `uq`, observing the speed reading:

| `uq` | vel mean | vel std | measured dθ/dt |
|---|---|---|---|
| 0.5 V | 21.61 | **0.51** | 21.85 |
| 1.0 V | 40.24 | 0.91 | 40.17 |
| 2.3 V | 58.14 | 1.85 | 57.91 |
| 4.0 V | 66.59 | 2.78 | 65.92 |

Two decisive conclusions:

1. **The velocity estimate is very smooth** (std only 0.51 rad/s at 21 rad/s) ⇒ sensor, `update_velocity_estimate()` and filtering are all healthy.
2. **The plant gain is very high**: `0.5 V → 21 rad/s` ≈ **42 rad/s/V**, no-load ceiling ≈ 66 rad/s at 6.9 V.

Hence the default `kp = 0.30 V/(rad/s)` implies a loop gain of about `0.30 × 42 ≈ 12.6` — **roughly one order of magnitude above what is stable**. With `ki = 12`, the integral clamp is `voltage_limit / ki = 0.575`, so an error of 20 rad/s saturates the output in **~29 ms** ⇒ a limit cycle is unavoidable.

### 11.3 Position mode (discriminating test)

| Test | Result |
|---|---|
| Position hold (target = current angle) | drift **0.0000 rad**, `vel` std **0.01**, `uq` mean **0.01 V** ⇒ sensor and FOC are perfectly clean at standstill |
| Position step +0.5 rad | large overshoot: at t=0.14 s the rotor had already passed the target at 37.4 rad/s; `uq` oscillated while saturating at ±6.9 V; no convergence within 2 s |

→ Confirms the deviation is **not** in the sensor but in the velocity inner loop: gain too high plus measurement lag (5-sample window + LPF α=0.25 ⇒ ≈30–40 ms equivalent lag), while the motor can go 0 → 60 rad/s in 100 ms.

---

## 12. Gain Sweeps and Tuning

### 12.1 Round 1 — around the defaults (target 20 rad/s)

| (kp, ki) | n | vel mean | vel std | vel min | vel max | dθ/dt | `uq` sat |
|---|---|---|---|---|---|---|---|
| (0.30, 12.0) default | 10 | 30.01 | 19.17 | −5.02 | 51.21 | 15.47 | 30 % |
| (0.30, 4.0) | 10 | 20.51 | 24.54 | −15.94 | 50.98 | 19.79 | 40 % |
| (0.30, 2.0) | 10 | 19.22 | 25.30 | −21.57 | 53.79 | 19.61 | 30 % |
| (0.30, 1.0) | 10 | 21.09 | 25.69 | −19.44 | 51.01 | 19.40 | 40 % |
| (0.60, 1.0) | 10 | 16.18 | 26.16 | −22.12 | 52.42 | 17.66 | 60 % |
| (1.00, 2.0) | 10 | 16.03 | 25.39 | −23.32 | 41.63 | 14.58 | 80 % |
| (2.00, 4.0) | 10 | 15.10 | 27.12 | −23.50 | 48.04 | 12.86 | 100 % |

Conclusion: **lowering `ki` does not help, raising `kp` makes it worse** ⇒ the problem is the magnitude of the proportional gain, not the integrator.

### 12.2 Round 2 — small gains (target 20 rad/s)

| (kp, ki) | n | vel mean | vel std | vel min | vel max | dθ/dt | `uq` sat |
|---|---|---|---|---|---|---|---|
| (0.020, 0.30) | 10 | 20.16 | 0.43 | 19.53 | 21.23 | 19.74 | 0 |
| (0.010, 0.10) | 11 | 20.02 | 0.54 | 18.80 | 20.79 | 19.70 | 0 |
| (0.020, 0.10) | 10 | 19.45 | 0.67 | 18.68 | 20.75 | 19.75 | 0 |
| (0.050, 0.30) | 10 | 19.71 | 0.68 | 18.85 | 21.52 | 19.74 | 0 |
| (0.010, 0.05) | 10 | 18.83 | 0.79 | 17.52 | 20.35 | 19.48 | 0 |
| **(0.030, 0.50) selected** | 10 | 19.97 | 0.62 | 19.09 | 21.05 | **19.97** | **0** |
| (0.005, 0.05) | 10 | 19.40 | 1.00 | 16.91 | 20.16 | 19.71 | 0 |

Score used: `score = vel_std + |dθ/dt − target|`; `(0.03, 0.5)` won (0.648).

### 12.3 Full speed-range retest with the selected gains (`kp=0.03 / ki=0.5 / pos_kp=8`)

| Target rad/s | vel mean | vel std | vel range | dθ/dt | `uq` sat |
|---|---|---|---|---|---|
| 2 | 1.52 | 2.23 | −0.61 … 5.77 | 1.94 | 0 |
| 5 | 4.26 | 3.14 | 0.19 … 8.86 | 5.04 | 0 |
| 10 | 10.35 | 1.12 | 8.38 … 12.34 | 9.99 | 0 |
| 20 | 19.81 | 0.72 | 18.60 … 20.94 | 19.76 | 0 |
| 40 | 39.90 | 1.47 | 37.98 … 42.41 | 39.88 | 0 |
| 60 | 60.67 | 2.06 | 57.97 … 63.46 | 59.11 | 0 |

Compared with the defaults, the 20 rad/s standard deviation drops from **19.17 → 0.72** (26× better) with **0 % saturation across the whole range**.

> At 2 rad/s (≈19 rpm) the std is still 2.23 rad/s — a measurement-resolution limit: `HAL_GetTick()` has 1 ms resolution and the 5-sample window sees only a few quantization steps at low speed (12-bit = 0.088°/LSB). See §14 for improvements.

`SAVE` was issued, so the gains are persisted in Flash:

```
OK: saved
gains kp=0.03 ki=0.5 pos=8.0
flash params=1 config=1
```

---

## 13. Final State and Flash Layout

### 13.1 Runtime state

```
mode=0 en=0 fault=0x00 st=0x22
ang=1889.079 vel=0.000 tgt=0.000 uq=0.000
sensor=1 node=1
```

### 13.2 Measured parameter-journal layout

Parameter page `FLASH_PARAM_ADDR = 0x08007800` (page 30), config page `FLASH_CONFIG_ADDR = 0x08007C00` (page 31); journal slots start at page offset `JOURNAL_OFFSET = 128`, slot size 64 B:

| Address | Content |
|---|---|
| `0x08007880` | params record: `a5a5a5a5` + `00010002` (params v2), poles=7 … |
| `0x080078C0` | config record: `a5a5a5a5` + `00010001` (config v1), commit `3253464d` |
| `0x08007900` | config record (newer): `a5a5a5a5` + `00010001`, commit `3253464d` |
| `0x08007C00` | **legacy `FCLB` record from the old firmware** (`46434c42 0700 …`), not a journal slot, not erased, ignored by the new firmware |

> Known issue: the legacy `FCLB` record's magic/version is incompatible with the new firmware format (`0xA5A5A5A5` / `0x00010002`), so the first boot of the new firmware reported `flash params=0 config=0` and fell back to defaults. New-format records have since been written by `CAL` + `SAVE`.

---

## 14. Conclusions and Remaining Items

### 14.1 Resolved

| # | Issue | Resolution |
|---|---|---|
| 1 | "Chip not identifiable" (PDF) | Working probe + correct wiring; `DEV_ID=0x412` → STM32F103C6T6 confirmed |
| 2 | "UART commands unanswered" (PDF) | The board ran a foreign firmware; after flashing this project's ELF, `INFO/STATUS/HELP` all work |
| 3 | `FAULT_SENSOR (0x01)` | AS5600 `ML=1` was misread as a hard fault; now "MD required, ML warn-only, MH still fault" |
| 4 | `%.2f / %.3f` echoed literally | Precision parsing added to the custom printf |
| 5 | Low-speed closed-loop oscillation | Tuned to `kp=0.03 / ki=0.5` and persisted with `SAVE` |
| 6 | Not calibrated | `CAL` passed and auto-saved to Flash |

### 14.2 Remaining / recommendations

| # | Item | Notes and recommendation |
|---|---|---|
| 1 | **Magnet air gap too large (`ML=1`)** | Readings are stable (±1 LSB) but a weak field lowers angle SNR and margin. Reduce the magnet-to-AS5600 gap to 0.5–3 mm so `ML` clears; monitor the `magnet_too_weak` flag |
| 2 | **Low-speed velocity resolution** | `HAL_GetTick()` 1 ms resolution limits low-speed estimation. Use a microsecond timestamp from a timer, or widen the velocity window (`APP_VEL_WINDOW`) |
| 3 | **120 rad/s unreachable** | No-load ceiling at 6.9 V is ≈66 rad/s. Raise the bus voltage or lower `MOTOR_VELOCITY_LIMIT` to what is actually achievable |
| 4 | **Anti-windup strategy** | `integ_max = voltage_limit / ki` only clamps the integral; there is no conditional integration ("stop integrating while saturated"). Add `if (u_unclamped != u) skip integrate` |
| 5 | **Reset vector changed** | After the fix `Reset = 0x08001939` (was `0x080018DD`); update any hardcoded tooling |
| 6 | **Debugging discipline** | A leftover OpenOCD process keeps the ST-Link busy and yields `jtag status contains invalid mode value - communication failure`; breakpoint sampling slows the CPU ~40× and skews timing — use UART polling for measurements |
| 7 | **Position/ratchet targets clipped to ±1000 rad (NOT fixed)** | `float limit = 1000.0f;` in `MotorApp_ApplyCommand()` also applies to POSITION/RATCHET, while `shaft_angle` is an unbounded multi-turn value. Past 1000 rad (≈159 turns) every position command is clipped to 1000 and the motor **runs away at full speed** toward 1000 rad. Temporary workaround: issue `ZERO` first; permanent fix in §15.8 |
| 8 | **Ratchet output not limited (NOT fixed)** | The `MOTOR_MODE_RATCHET` branch only clips to `voltage_limit` (6.9 V), but a 15° detent needs <1 V. On large errors the output saturates at 6.9 V → the rotor overshoots the detent (measured: 1 in 10 steps skipped two detents at k=4) |

---

## 15. Second Round: Position and Ratchet Mode Measurements

Preconditions: velocity loop tuned to `kp=0.03 / ki=0.5 / pos_kp=8` (saved), `cal=1`, `fault=0x00`, status `st=0x22`.

### 15.1 Defect found: position/ratchet targets clipped to ±1000 rad

Clipping in `MotorApp_ApplyCommand()`:

```c
float limit = 1000.0f;                       /* ← also used for POSITION / RATCHET */
if (mode == MOTOR_MODE_TORQUE)        { limit = voltage_limit;  }
else if (mode == MOTOR_MODE_VELOCITY) { limit = velocity_limit; }
g_motor.target = _constrain(value, -limit, limit);
```

`shaft_angle`, however, is a non-wrapping multi-turn value. At the time `ang = 1889.08 rad` (≈301 turns), so every position target was clipped to 1000 rad:

| Command sent | `tgt` reported by `STATUS` |
|---|---|
| `P 1889.3300` | **`tgt = 1000.0`** |
| `R 1889.5920` | `tgt = 1000.0` |

The consequence is a **full-speed runaway** (all six step tests behaved this way):

| Test | final ang | final error | peak\|err\| | settle | tail p-p | `uq` |
|---|---|---|---|---|---|---|
| step +0.25 rad | 1826.50 | +62.84 | 62.84 | never | 6.98 | 6.90 |
| step +0.50 rad | 1762.26 | +65.74 | 65.74 | never | 6.75 | 6.90 |
| step +1.00 rad | 1700.74 | +64.52 | 64.52 | never | 6.77 | 6.90 |
| step +3.00 rad | 1640.79 | +66.23 | 66.23 | never | 6.47 | 6.90 |
| step +6.283 rad | — | +68.95 | 68.95 | never | 6.30 | 6.90 |
| step −1.00 rad | — | +63.04 | 63.04 | never | 6.42 | 6.90 |

Constant **−39 rad/s** regression (63 rad lost in 1.6 s) with `uq` pinned at 6.9 V. This cannot happen while `ang` is small (round 1 measured position mode at `ang=687` and it worked), which is why round 1 passed and round 2 suddenly “ran away” — one root cause, two manifestations depending on accumulated angle.

> **The pos_kp sweep in this section (2/4/8/12/20/40) is invalid**: every trial ran under runaway conditions (errors 24–64 rad) and says nothing about the position-loop gain. It must be repeated after the clip is fixed.

### 15.2 Position loop after `ZERO` (valid data, workaround path)

After `ZERO` (`OK: angle zeroed`, `ang` 1889.08 → 0.0000) position mode works immediately:

```
P 0.5000
  ang=  0.0330  err=+0.4670  vel=  0.52  uq= 0.32
  ang=  0.5450  err=-0.0450  vel=  3.96  uq=-0.00   ← on target within 100 ms, slight overshoot
  ang=  0.5350  err=-0.0350  vel=  0.10  uq= 0.08
  ang=  0.5320  err=-0.0320  vel=  0.00  uq=-0.05   ← steady-state residual 1.8°
```

| Metric | Value |
|---|---|
| Step size | +0.5 rad |
| Settling | ≈0.25 s |
| Overshoot | +0.045 rad (9 %) |
| Steady-state residual | **−0.032 rad (1.8°)** |
| Steady `uq` | ≈0 V (no holding torque) |

Cause of the residual: the position loop outputs a **velocity setpoint**, and the velocity loop has `kp=0.03`. A 0.032 rad error → `vsp = 8 × 0.032 = 0.26 rad/s` → velocity-loop output only `0.03 × 0.26 ≈ 0.008 V`, far below the ≈0.18 V stiction (§15.3). Position mode therefore inherits the low-speed deadband described in §12.

### 15.3 Measured stiction / cogging threshold (open-loop torque ramp)

| `uq` | Δangle | speed | Reading |
|---|---|---|---|
| 0.03 V | 0.057° | −0.03 | no motion |
| 0.05 V | 0.057° | 0.00 | no motion |
| 0.08 V | 0.057° | 0.00 | no motion |
| 0.10 V | 0.172° | 0.00 | no motion |
| 0.13 V | 0.286° | 0.00 | no motion |
| 0.16 V | 0.802° | 0.00 | threshold (just yielding) |
| 0.20 V | **3.782°** | 0.03 | snaps into the next cogging well |
| 0.25 V | 0.974° | −0.04 | stops inside the well |
| 0.30 V | 242.1° | 10.49 rad/s | **breaks free, keeps rotating** |
| 0.40 V | 508.7° | 17.16 rad/s | rotating |
| 0.50 V | 720.9° | 23.30 rad/s | rotating |

Conclusion: **stiction ≈0.16–0.20 V** (kinetic friction much lower); one cogging step ≈3–4°.

### 15.4 Ratchet mode (mode 4): single-detent steps

Command: `R <target angle>`; the firmware snaps to `detent = round(target/step) × step`. Defaults: `step=15° k=4.0 V/rad d=0.04 V/(rad·s)`.

Five consecutive single steps (+15° each):

| Step | final error | peak\|err\| | settle | tail p-p | `uq` |
|---|---|---|---|---|---|
| #1 | +4.87° | 0.157 | never | 0.038 | 0.42 |
| #2 | −2.19° | 0.347 | never | 0.274 | 1.37 |
| #3 | +2.84° | 0.333 | never | 0.022 | 0.60 |
| #4 | −0.67° | 0.309 | never | 0.273 | 1.23 |
| #5 | −2.80° | 0.392 | never | 0.003 | 1.25 |
| jump +5 detents | **+9.29°** | 1.258 | never | 0.342 | 2.22 |
| snap test (target +2.9° off) | −0.75° | 0.148 | never | 0.036 | 0.24 |

Detent snapping itself works (a target 2.9° off still snaps to the correct detent), but **steady accuracy is only ±3°, a 5-detent jump ends 9.3° off**, and some steps show a 0.27 rad (15°) tail oscillation.

### 15.5 Stiffness `k` / damping `d` / detent-pitch sweeps

Stiffness (`d=0.04`, single 15° step):

| `k` [V/rad] | final error | peak\|err\| | tail p-p | `uq` max | Reading |
|---|---|---|---|---|---|
| 1 | +2.05° | 0.276 | 0.0020 | 0.14 | stable but soft |
| 2 | +4.61° | 0.296 | 0.0030 | 0.20 | stable, larger error |
| **4** | −2.22° | 0.339 | 0.0080 | 1.06 | default, occasional overshoot |
| 8 | **−29.73°** | 0.519 | 0.8330 | 5.54 | **unstable (skips a detent)** |
| 16 | +8.43° | 0.709 | 0.9340 | 6.90 | unstable, saturated |
| 30 | +12.97° | 1.339 | 1.0100 | 6.90 | unstable, saturated |

Damping (`k=4`, single 15° step):

| `d` [V/(rad/s)] | final error | peak\|err\| | tail p-p | `uq` max | Reading |
|---|---|---|---|---|---|
| 0.01 | +1.78° | 0.208 | 0.0010 | 0.33 | very quiet, soft |
| 0.02 | +3.32° | 0.293 | 0.0020 | 0.54 | quiet |
| **0.04** | +0.33° | 0.320 | 0.0000 | 0.94 | default, 0.40 s settle |
| 0.08 | −20.71° | 0.393 | 0.6300 | 3.98 | unstable |
| 0.15 | −3.73° | 0.764 | 0.6010 | 6.90 | unstable, saturated |
| 0.30 | −41.93° | 0.828 | 0.1170 | 6.90 | saturated |
| 0.60 | −84.17° | 1.469 | 0.3110 | 6.90 | fully unstable |

Detent pitch (`k=4 d=0.04`):

| Pitch | final error | peak\|err\| | tail p-p | `uq` max |
|---|---|---|---|---|
| 5° | −2.13° | 0.076 | 0.0020 | 0.47 |
| 10° | **−0.03°** | 0.135 | 0.0000 | 0.16 |
| 15° | −2.49° | 0.307 | 0.0000 | 0.91 |
| 30° | −2.11° | 0.478 | 0.0000 | 1.25 |
| 45° | +1.13° | 0.821 | 0.0490 | 2.04 |

### 15.6 Repeatability (10 consecutive single steps per setting)

Criteria: `double` = travel > 1.5 detents; `quiet` = last 10 samples p-p < 0.02 rad.

| (pitch, k, d) | mean error over 10 | max \|err\| | max \|err\| (deg) | double-steps | quiet runs |
|---|---|---|---|---|---|
| 15°, k=4, d=0.04 (default) | −0.008 rad | 0.130 | 7.44° | **1** | 5 |
| **15°, k=3, d=0.04 (recommended)** | +0.006 rad | 0.093 | **5.32°** | **0** | 8 |
| 15°, k=2, d=0.04 | +0.071 rad | 0.138 | 7.91° | 0 | 10 |
| 15°, k=2, d=0.02 | +0.040 rad | 0.138 | 7.91° | 0 | 9 |
| 15°, k=1, d=0.04 | +0.204 rad | 0.204 | 11.71° | 0 | 10 |

### 15.7 Quantitative conclusions for ratchet mode

1. **Static error law**: `err_static ≈ uq_stiction / k ≈ 0.18 / k [rad]`. Measured: k=1 → 0.204 rad (predicted 0.18), k=4 → 0.045 rad (predicted 0.045). The model matches the data, so the residual is **not** sensor error but the unavoidable result of **stiction plus finite stiffness**.
2. **`k` is capped by damping and output range**: at `k ≥ 8` the output reaches 6.9 V, the rotor crosses the detent at 60 rad/s and gets pulled back — a ±0.8 rad limit cycle.
3. **`d` must stay ≤0.04**: at `d ≥ 0.08` the damping term itself destabilises (velocity estimate has a ~10 ms window + LPF lag, and low-speed noise is large).
4. **The default `k=4` skips two detents about 10 % of the time**, which is unacceptable for a “click” knob; `k=3/d=0.04` gave 0 double-steps and 8/10 quiet runs over 10 trials and is the best measured combination (persist with `RATCHET 15 3.0 0.04 SAVE`).

### 15.8 Recommended firmware changes (**not implemented in this round**)

| # | Location | Change | Purpose |
|---|---|---|---|
| 1 | `motor_app.c` `MotorApp_ApplyCommand()` | Stop using 1000 for POSITION/RATCHET; use a large constant (e.g. `1.0e6f`) or only check `isfinite` | Removes the long-run runaway (§15.1) |
| 2 | `motor_app.c` RATCHET branch | Clip `uq` to `±APP_RATCHET_VOLTAGE_MAX`, suggested 2.0 V | Prevents detent overshoot (§15.5) |
| 3 | `app_config.h` | `APP_RATCHET_VOLTAGE_MAX 2.0f`; default `APP_RATCHET_STIFFNESS` → 3.0f | Matches the measured optimum |
| 4 | RATCHET branch | Add a short-range integrator (only when `\|err\| < 1` detent, clamped ±0.3 V) | Removes the stiction residual (§15.7) |
| 5 | Velocity estimate | Use a longer window / microsecond timestamps at low speed | Improves both position residual and the usable `d` |

### 15.9 No source changes, no reflash in this round (verifiable)

| File | Last modified | SHA-256 (first 16) | Note |
|---|---|---|---|
| `User/Application/motor_app.c` | 2026-11-27 10:15 | `DFB171EF5DD5D68C` | unchanged (clip defect still present) |
| `User/Application/app_config.h` | 2026-11-27 10:07 | `35A33E5744C6851E` | unchanged |
| `User/Encoder/MagneticSensor.c` | 2026-12-04 14:42 | `18DE8968C1924185` | round-1 fix |
| `Core/Src/usart.c` | 2026-12-04 14:42 | `F80AD828A1A65D5D` | round-1 fix |
| `Debug/2804_reference_soure.elf` | 2026-12-04 14:43 | `BC42782F053ADE24` | identical to the image on the chip, not rebuilt |

### 15.10 End-of-session state

| Item | State |
|---|---|
| Last successful read | `mode=0 en=0 fault=0x00 st=0x22 ang=80.283 vel=0.018 tgt=0.000 uq=0.000` |
| Parameters in Flash | `kp=0.03 ki=0.5 pos=8.0`; `ratchet 15deg k=4.00 d=0.04`; `cal=1` |
| Parameters in RAM | same (`RATCHET 15 4.0 0.04` restored, not saved) |
| Torque output | `EN 0`, `uq=0`, motor free |
| **Probe state** | **Both ST-LINK (`0483:3748`) and DAPLink (`0D28:0204`) disappeared from USB; COM25 no longer exists** — reconnect USB / check supply before continuing |
| Left over | The five improvements in §15.8 are not implemented; defects 7/8 of §14.2 remain in the firmware |

---

## 16. Reproduction Steps

```text
1) Probe and chip identification
   openocd -f f103_ocd.cfg -f target/stm32f1x.cfg        # expect: Target voltage 3.27V, device id 0x10006412
   pyocd read DBGMCU_IDCODE(0xE0042000) / UID96(0x1FFFF7E8) / full dump → backup\

2) Build
   make -C Debug -j4 all                                  # expect: text 28056 / data 36 / bss 2984

3) Flash (preserving the parameter pages)
   openocd ... -c "init; reset halt; flash write_image erase <ELF>; verify_image <ELF>; reset run; shutdown"

4) UART self-test (COM25, 115200 8N1)
   HELP / INFO / STATUS        → sensor=1, fault=0x00, st=0x22

5) Calibration (motor must spin freely, no load)
   CAL                          → "CAL: OK", auto-saved (params=1 config=1)

6) Closed-loop tuning
   GAIN 0.03 0.5 8.0            → std 0.72 at 20 rad/s
   SAVE                         → persist

7) Acceptance
   V 10 / V 20 / V 40 / V 60    → |dθ/dt − target| < 1 rad/s, uq unsaturated

8) Position mode (issue ZERO first to dodge the ±1000 rad clip, see §15.1)
   EN 0 / ZERO / P <current+1.0>  → on target in 0.25 s, residual ≈ 0.03 rad

9) Ratchet / detent mode
   RATCHET 15 3.0 0.04 [SAVE]   → single-step error ≤ 5.3°, no double-steps
   R <target angle>              → snaps to the nearest detent
   EN 0
```

---

## Appendix A — Key log excerpts from this session

```text
Info : STLINK V2J37S7 (API v2) VID:PID 0483:3748
Info : Target voltage: 3.273896
Info : [stm32f1x.cpu] Cortex-M3 r1p1 processor detected
Info : [stm32f1x.cpu] target has 6 breakpoints, 4 watchpoints
Info : device id = 0x10006412
Info : flash size = 32 KiB
Warn : Adding extra erase range, 0x08006dbc .. 0x08006fff
wrote 28092 bytes from file D:/XIAO_test/MFSZ26/f103_demo/Debug/2804_reference_soure.elf in 1.813378s (15.128 KiB/s)
verified 28092 bytes in 0.460334s (59.595 KiB/s)
```

```text
(GDB I²C dissection)
Breakpoint 1, i2c_write_byte (value=108 'l')     $1 = 0x6c    → 0x6C = 0x36<<1
Value returned is $2 = 0                                      ← ACK OK
Breakpoint 1, i2c_write_byte (value=11 '\v')     $3 = 0xb     ← register 0x0B
Value returned is $4 = 0                                      ← ACK OK
Breakpoint 1, I2C_Soft_Read (address=54 '6', reg=11 '\v', data=0x2000279c, length=3)
Value returned is $3 = 0
0x2000279c:  0x33  0x09  0xeb    → status=0x33 (MD=1, ML=1)  raw=0x09EB
```

```text
(manual-rotation observation, 616 points @ 7 Hz via breakpoints)
S00002 t=391ms  r=0 st=33 raw=0666   143.96°
S00380 t=1819ms r=0 st=33 raw=0666   143.96°
S00382 t=~1900ms r=0 st=33 raw=057D  123.49°   ← −231 LSB = −20.3°
S01232 t=2702ms r=0 st=33 raw=0583   123.75°
```

## Appendix B — Files produced / modified

| File | Description |
|---|---|
| `User/Encoder/MagneticSensor.c` | Modified: sensor validity check (MD required / ML warning / MH fault) + new `magnet_too_weak` |
| `Core/Src/usart.c` | Modified: printf supports `.precision` |
| `Debug/2804_reference_soure.elf` | Rebuilt artifact (28 092 B flash) |
| `backup/onboard_pre_flash_2026-12-04.bin` | Full 32 KiB on-board backup before flashing |
| `backup/onboard_post_flash_2026-12-04.bin` | Read-back after the first flash |
| `backup/onboard_after_fix_cal_2026-12-04.bin` | Read-back after fix + calibration + tuning |
| `DEBUG_REPORT_CN.md` / `DEBUG_REPORT.md` | This report (Chinese / English, standalone, separate from the READMEs) |
