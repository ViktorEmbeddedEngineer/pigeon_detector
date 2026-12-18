# Outdoor Pigeon Detector (ESP32-C3, VL53L8CX & LCD 16x2)

An outdoor, solar-and-battery-ready railing monitor built with **ESP32-C3 Mini**, **ST VL53L8CX (8×8 multi-zone ToF)**, and a **16×2 I2C LCD**. It detects pigeon-sized birds perching on a railing at **0.5–1.5 m**, counts multiple birds independently, separates large objects/people, filters out small birds, leaves, and rain, and outputs short English status messages to both LCD and Serial without Wi-Fi or Telegram.

> **Status:** Complete firmware (11 files, 100% English, zero comments, non-blocking FSM) verified by static audit and host-side GCC simulations. Field hardware measurements are pending (see [Field Acceptance Checklist](#field-acceptance-checklist)).

---

## Key Features

- **Multi-bird counting:** Tracks up to 8 clusters/tracks independently; reports as soon as each bird stabilizes for **~1 s** and updates the total count on both arrival and departure (`0 -> 1 -> 2 -> 1 -> 0`).
- **Large object separation:** People or oversized objects are reported separately as `Large object` (or `Bird + LargeObj` if a valid bird is also present).
- **Noise rejection:** Silently ignores small birds, falling/fluttering leaves, raindrops, glass droplets (`< 25 cm`), and brief pass-bys.
- **Low-power design:** Uses VL53L8CX **4×4 Autonomous (2 Hz)** wakeups + ESP32-C3 **Light-sleep** (SRAM retained) + soft **LCD sleep** (backlight/display turns off after **5 s** of inactivity).
- **Standalone local output:** Synchronized English messages on a 16×2 I2C LCD and USB Serial (`115200 baud`).

---

## Hardware Wiring (Pinout)

| Peripheral / Signal | ESP32-C3 Mini | Details / Notes |
| :--- | :--- | :--- |
| VL53L8CX `SCK` | `GPIO6` | SPI clock, 3 MHz |
| VL53L8CX `MOSI` | `GPIO7` | SPI data out |
| VL53L8CX `MISO` | `GPIO2` | Strapping pin — do not pull LOW on boot |
| VL53L8CX `CS` | `GPIO10` | Active LOW; add 10–47 kΩ pull-up to 3.3V (held HIGH in sleep) |
| VL53L8CX `LPn` | `GPIO5` | Held HIGH in sleep via `gpio_hold_en` |
| VL53L8CX `INT` | `GPIO4` | Active LOW open-drain wake interrupt; `INPUT_PULLUP` + external pull-up recommended |
| VL53L8CX `SPI_I2C_N` | `3.3V` | Tied HIGH to force SPI mode |
| VL53L8CX `PWR_EN` | `3.3V` | Hardwired HIGH with 100 nF + bulk decoupling cap |
| LCD 16×2 `SDA` | `GPIO1` | I2C 100 kHz, default address `0x27` |
| LCD 16×2 `SCL` | `GPIO3` | I2C 100 kHz (use 3.3V logic level / level shifter) |

---

## Project Structure

```text
pigeon_detector/
├── config.h               # Pins, SPI/I2C settings, thresholds, ROI, and timers
├── tof_sensor.h/.cpp      # VL53L8CX SPI 3 MHz driver, background learning, 4x4 wake mask
├── bird_detect.h/.cpp     # BFS clustering, A2/B2 sizing & ROI, multi-track & Welford filter
├── power_mgr.h/.cpp       # ESP32-C3 Light-sleep (GPIO4 INT + Timer wake)
├── lcd_display.h/.cpp     # 16x2 I2C LCD + Serial sync, 5 s auto-sleep
├── pigeon_detector.ino    # 6-state non-blocking FSM coordinator
└── test_bird_detect.cpp   # Host-side unit tests (#ifndef ARDUINO)
```

---

## Detection Algorithm & FSM

1. **Startup Background (`baseBg`):** Discards warm-up frames and averages 20 frames (8×8) and 6 frames (4×4) for static surfaces in `0.3–1.5 m`. Open-sky zones default to `1600 mm` so the detection ceiling remains `1.5 m`.
2. **Stage 1 — Low-Power Monitoring (4×4 Autonomous, 2 Hz, 10 ms integration):** MCU stays in **Light-sleep**. Hardware wake threshold (`VL53L8CX_IN_WINDOW`) triggers `INT` only when an object is between `250 mm` and `min(1500 mm, activeBg4x4 - 100 mm)`.
3. **Stage 2 — Verification (8×8 Continuous, 10 Hz):**
   - **Raw filtering:** Accepts only `target_status == 5` (drops rain/multi-pulse `status 9`), `range_sigma_mm <= 35 mm`, range `500–1500 mm`, and `>= 100 mm` closer than `baseBg`.
   - **BFS Clustering (8-connected):** Groups adjacent foreground zones with depth delta `<= 220 mm` across the full 8×8 grid.
   - **Sizing (A2):** Corrects off-axis angle (`cos(theta)` for 45° FoV) and normalizes `signal_per_spad` by $d^2$ to weight edge zones (`0.25–1.0`), preventing small straddling targets at `1.4 m` from inflating.
   - **Classification (B2, perpendicular mount, Railing ROI = rows `2–5`, cols `0–7`):**
     - **Bird:** Fully inside rows `2–5`, not touching `>= 3` borders or left+right borders, area `220–950 cm²`, sides `12–40 cm`, aspect ratio `<= 2.5`, `>= 2` zones (`>= 1` zone if distance `>= 1350 mm`).
     - **Large Object:** `> 32` zones, or area `> 950 cm²`, or (`>= 4` zones & side `> 40 cm`), or border/ROI overflow with area `>= 220 cm²`.
     - **Noise:** Silently discarded.
   - **Temporal Tracking:** Each cluster requires `>= 1000 ms`, `>= 8` valid frames, anchor drift `<= 1.8` zones / `<= 12 cm`, and Welford depth std `<= 6.0 cm`. Confirmed tracks are dropped after 3 consecutive missing frames.
4. **FSM States:** `STATE_BOOT_LEARN` → `STATE_ARM_SLEEP` → `STATE_LIGHT_SLEEP` → `STATE_VERIFY_8X8` / `STATE_CHECK_OCCUPANCY` (10 s timer when objects are present; 30 s when clutter wake mask is active) / `STATE_FAULT_RETRY`.

---

## LCD & Serial Output Reference

Both **LCD 16×2** and **Serial (`115200 baud`)** display identical English messages:

| Condition | LCD Line 1 | LCD Line 2 | Serial Output |
| :--- | :--- | :--- | :--- |
| Boot / learning background | `Starting...` | `Please wait` | `Starting... \| Please wait` |
| Sensor init/SPI error | `Sensor error` | `Retrying...` | `Sensor error \| Retrying...` |
| Empty railing | `Monitoring` | `Birds: 0` | `Monitoring \| Birds: 0` |
| Bird(s) on railing | `Bird on rail` | `Birds: N` | `Bird on rail \| Birds: N` |
| Large object / person only | `Large object` | *(blank)* | `Large object` |
| Bird(s) + large object | `Bird + LargeObj` | `Birds: N` | `Bird + LargeObj \| Birds: N` |

---

## Setup & Flashing

1. In **Arduino IDE**, install the **esp32** board package and select **ESP32C3 Dev Module**.
2. Install libraries: **STM32duino VL53L8CX** and **LiquidCrystal I2C**.
3. Ensure old `telegram_notify.h/.cpp` files are removed from the project folder.
4. Mount the VL53L8CX **perpendicular** to the railing at `0.5–1.5 m`, aligned so the railing spans rows `2–5`.
5. Keep the railing clear during the first `3–5 s` after power-up for background learning.
6. Flash `pigeon_detector.ino` and open Serial Monitor at `115200 baud`. (Adjust `LCD_I2C_ADDR` in `config.h` if your module uses `0x3F` instead of `0x27`.)

---

## Simulation Verification

Run the host-side unit tests in **PowerShell**:

```powershell
g++ -std=c++17 -Wall -Wextra -Werror test_bird_detect.cpp bird_detect.cpp -lm -o test_bird_detect.exe; if ($?) { .\test_bird_detect.exe }
```

**Verified Results (GCC, exit code `0`, zero warnings):**
- **Static Audit (11/11 files):** `0` comments, `100%` English ASCII, `0` `delay()`, `0` Wi-Fi/Telegram dependencies.
- **Unit Tests (`4/4 PASSED`):** Single bird near (`0.52 m`) & far (`1.49 m`, 1 zone); staggered multi-bird count `0 -> 1 -> 2 -> 1 -> 0` across Light-sleep; rain (`status=9`/`sigma=60`), small straddling bird & fluttering leaf rejection; large object 1 s filter & combined `Bird + LargeObj`.
- **Full Firmware Mock Simulation (`PASSED`):** Verified I2C init (`GPIO1/GPIO3`), 5 s LCD auto-sleep/wake cycle, and exact Serial/LCD message sequence.

---

## Field Acceptance Checklist

Simulation does not replace outdoor hardware testing. Validate on the prototype before deployment:

- [ ] **TC-01:** Pigeon-sized model (`~300–650 cm²`) detected at `0.5 m`, `1.0 m`, and `1.5 m` in `~1 s`.
- [ ] **TC-02:** Two birds arriving/leaving separately update `0 -> 1 -> 2 -> 1 -> 0` within `<= 10 s`.
- [ ] **TC-03:** Small birds, leaves, and quick pass-bys (`< 0.8 s`) stay at `Monitoring / Birds: 0`.
- [ ] **TC-04:** Water mist and lens droplets cause zero false alerts.
- [ ] **TC-05:** Person/large object triggers `Large object` (or `Bird + LargeObj` with a bird present).
- [ ] **TC-06:** Stable background and no false wake loops under direct sunlight.
- [ ] **TC-07:** Measure current draw in Light-sleep, LCD-on, and 8×8 active modes on the battery/solar rail.