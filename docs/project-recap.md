# Flight Computer 2026–27 — Project Recap

**Last updated:** 2026-12-20  
**Primary hardware:** LILYGO T-Beam Supreme (ESP32-S3)  
**Original source archive:** `flight-computer-2026-27-main.zip`

This document consolidates the original flight-computer source, hardware/pin notes, PMU and battery troubleshooting, and the separate Arduino motor/OLED bring-up work. It distinguishes verified observations from assumptions and unfinished work.

---

## 1. Project overview

The project is a T-Beam Supreme-based rocket flight computer. The original firmware is written in **Rust** using `esp-hal`, Embassy async tasks, and `embedded-graphics`. Its current source is a starting flight-computer framework with:

- A flight-state machine: idle, armed, burn, coast, descent, landed.
- An SH1106 128×64 OLED status display.
- SX1262 LoRa telemetry transmission.
- AXP2101 PMU rail control and battery/USB voltage telemetry.
- A modular pin map and separate modules for flight logic, power, OLED, and LoRa.

The original repository is not an Arduino sketch. Arduino IDE was used separately for board bring-up, PMU diagnostics, and the current DRV8838 motor test. The motor is **not yet integrated** into the Rust flight-computer firmware.

## 2. Hardware inventory and known configuration

| Part | Role | Status / notes |
|---|---|---|
| LILYGO T-Beam Supreme | Main ESP32-S3 flight-computer board | Confirmed by user; exact PCB revision still unknown |
| AXP2101 | PMU / battery and power-rail controller | Expected I²C address `0x34` |
| SH1106 OLED, 128×64 | Onboard status display | Rust code probes `0x3D` then `0x3C`; actual address/variant should be confirmed |
| SX1262 | Onboard LoRa radio | Rust source includes initialization and telemetry broadcast |
| GPS | Position receiver/peripheral | PMU ALDO3 rail is assigned to GPS in source; actual rail mapping is unverified |
| Pololu DRV8838 carrier | Single brushed DC motor driver | External motor test; not integrated into Rust firmware |
| Brushed DC gearmotor with encoder | Motor/actuator being tested | Encoder connector exists; encoder has not been wired into the current test |
| External 5 V DC supply | DRV8838 motor power | User reports 5 V supply; exact current capability not recorded |
| LiPo / 18650 battery arrangement | Board power source under investigation | User measured a cell at 4.2 V in the PMU troubleshooting session |

## 3. Pin map

### 3.1 Original Rust project pin assignments

These are the assignments in `src/pins.rs` of the uploaded ZIP.

| Function | ESP32-S3 GPIO | Notes |
|---|---:|---|
| PMU I²C SDA | 42 | Dedicated PMU/RTC bus in project |
| PMU I²C SCL | 41 | Dedicated PMU/RTC bus in project |
| PMU interrupt | 40 | Defined in pin map; not currently used in main loop |
| OLED / peripheral I²C SDA | 17 | Separate I²C controller/bus |
| OLED / peripheral I²C SCL | 18 | Separate I²C controller/bus |
| LoRa SX1262 BUSY | 4 | Radio control |
| LoRa SPI SCK | 12 | SPI2 |
| LoRa SPI MISO | 13 | SPI2 |
| LoRa SPI MOSI | 11 | SPI2 |
| LoRa chip select / NSS | 10 | Radio control |
| LoRa reset | 5 | Radio control |
| LoRa DIO1 | 1 | Radio interrupt |

The Rust pin-map comments say the assignments were cross-checked against LilyGO/Meshtastic references. Still verify against the exact board revision before changing wiring.

### 3.2 Current motor test wiring (user-confirmed)

| DRV8838 signal | Connection |
|---|---|
| EN | T-Beam GPIO 38 |
| PH | T-Beam GPIO 39 |
| nSLEEP / SLP | T-Beam GPIO 21 |
| Motor supply | External 5 V DC supply |
| Motor outputs | Motor terminals connected to OUT1 and OUT2 |
| Ground | T-Beam ground and motor-supply/driver ground must be common |
| VCC logic supply | **Needs explicit confirmation: Pololu requires 1.8–7 V; connect T-Beam 3V3** |

The user explicitly corrected earlier guessed motor GPIO assignments. The current assignments are **EN=38, PH=39, nSLEEP=21**.

### 3.3 Important Pololu DRV8838 power details

The Pololu carrier has separate motor and logic supplies:

- **VIN:** reverse-protected motor-supply input; Pololu recommends using VIN for the motor supply. With this setup, connect the external 5 V motor supply to VIN.
- **VM:** motor supply after the carrier's reverse-protection circuit. It is generally an output/test point; do not treat VIN and VM as two independent supply inputs.
- **VCC:** separate logic supply, 1.8–7 V. Connect to the T-Beam's regulated 3.3 V logic rail.
- **GND:** connect driver, external supply, and T-Beam grounds together.
- **OUT1 / OUT2:** connect across the motor terminals.
- **PH:** direction selection.
- **EN:** enable/PWM speed control. EN low disables drive and dynamically brakes the motor; EN high enables drive.
- **nSLEEP / SLP:** high = awake/normal operation; low = sleep/coast. The Pololu carrier has a pull-up on this pin, but the GPIO can control it.

Do not connect 5 V to an ESP32 GPIO. Encoder outputs must also be verified as 3.3 V-safe before connecting to ESP32 pins. Check the actual carrier's printed labels and wiring before applying power.

Official reference: https://www.pololu.com/product/2990

## 4. Original Rust firmware contents

### 4.1 Build system

- Rust edition: 2024.
- Package: `flight-computer-2026-27`, version `0.1.0`.
- `esp-hal` approximately `1.2.2`, `esp-rtos` `0.4.0`, Embassy executor/time, `lora-phy` `3.0.1`, `embedded-graphics` `0.8.1`.
- Target: ESP32-S3, `no_std` / `no_main`.
- README build/deploy commands are for the ESP Rust toolchain on Linux:

```bash
cargo build --release
cargo run --release
espflash flash --monitor target/xtensa-esp32s3-none-elf/release/flight-computer-2026-27
```

The repository README is short and does not document a full sensor bring-up procedure.

### 4.2 Main task layout

`src/bin/main.rs` currently:

1. Initializes logging and ESP HAL/RTOS.
2. Creates PMU I²C on GPIO42/41.
3. Turns on the configured LoRa, GPS, and OLED PMU rails.
4. Enables battery and VBUS telemetry ADC channels.
5. Creates the OLED I²C bus on GPIO17/18.
6. Creates the LoRa SPI bus on GPIO12/13/11 and its control GPIOs.
7. Attempts SX1262 radio initialization; continues without broadcast if it fails.
8. Attempts OLED initialization; continues without display if it fails.
9. Starts a flight-loop task and a telemetry/display task.

A major unfinished item: the flight loop currently feeds `SensorSample::default()` (zero acceleration and zero altitude). Real IMU and barometer sensor drivers are not yet connected.

### 4.3 Flight state machine (`src/flight.rs`)

States:

1. `Idle`
2. `Armed`
3. `Burn`
4. `Coast`
5. `Descent`
6. `Landed`

Current transition logic uses five consecutive qualifying samples for debounce:

- Armed → Burn when vertical acceleration exceeds 2.0 g (with the 1 g baseline already removed).
- Burn → Coast when acceleration falls below 0.5 g.
- Coast → Descent when altitude drops more than 1 m below the peak altitude recorded so far.
- Descent → Landed when absolute acceleration is below 0.2 g and altitude is below 2 m.
- Idle remains Idle; the current code has no implemented command/path to arm the computer.

These are prototype thresholds, not flight-validated detection logic. The sensor sample currently contains only acceleration and altitude. No real sensor drivers, calibration, filtering, vertical-velocity estimation, or robust launch/landing logic are connected yet.

### 4.4 OLED (`src/oled.rs`)

- Hand-written SH1106 driver, 128×64 monochrome.
- Uses the Rust `embedded-hal-async` I²C interface and `embedded-graphics`; no Adafruit library required for this Rust implementation.
- Probes I²C address `0x3D`, then `0x3C`.
- Renders flight state, battery voltage/percentage, VBUS voltage, and radio status.
- Also has a scrollback `push()` function; using it replaces the telemetry screen contents until the next render.
- Display refresh is called from the telemetry task about every 500 ms.
- The display task's OLED orientation/column offset may need verification on the actual module.

### 4.5 PMU and power (`src/power.rs`)

- AXP2101 I²C address `0x34`.
- Project uses PMU bus GPIO42/41.
- Source assigns ALDO2 to LoRa, ALDO3 to GPS, and ALDO4 to OLED, all set to 3.3 V.
- **Important source-code warning:** `power.rs` itself says this ALDO mapping is based on a common T-Beam Supreme mapping but has not been measured against this physical board. Verify the rail-to-peripheral mapping against the exact schematic/board before relying on it.
- Reads battery voltage, VBUS voltage, and battery percentage.
- The source explicitly notes the AXP2101 does not expose the current/power telemetry fields assumed by some earlier diagnostic drafts. Do not infer current or power from this firmware's telemetry.

### 4.6 LoRa (`src/lora.rs`)

- Uses onboard SX1262, point-to-point LoRa (not LoRaWAN or Meshtastic).
- Frequency constant: 915 MHz (US band setting; verify local regulations and region before use).
- Spreading factor 7, bandwidth 500 kHz, coding rate 4/8, preamble length 8, configured TX power 20 dBm.
- Packet is 6 bytes: flight-state byte, battery mV (2 bytes), VBUS mV (2 bytes), battery percentage (1 byte; `0xFF` means unavailable).
- Receiver must use matching radio parameters and packet format.
- Source comments say no addressing or over-the-air encryption; other compatible receivers in range could receive the packet.
- Broadcast enable flag is initially `false` in the actual source, despite a nearby comment suggesting it is on by default. Explicitly enable it when ready to test.
- Radio init configures the SX1262 RF switch/TCXO/DC-DC interface; confirm regional radio settings and legal operating limits before field use.

## 5. PMU, battery, and power-button investigation

The PMU work was a separate Arduino diagnostic effort to understand battery/power-path behavior.

### Observations reported during troubleshooting

- Board powers/boots over USB-C.
- A LiPo/cell was measured at approximately 4.2 V.
- Battery polarity was checked and reported correct.
- One measurement found 0 V at the board battery input; a later measurement reported VBAT around 4.2 V while VSYS remained 0 V. These readings were taken at different points/times and should not be collapsed into one definitive diagnosis.
- Unpowered VSYS-to-GND resistance was reported as approximately 32.5 kΩ.
- The power-button switch was tested and appeared always open.
- Exact T-Beam Supreme board revision was not identified.
- A read-only diagnostic sketch was created using GPIO42/41 and AXP2101 address `0x34`.
- Register output included a range where `0x38`–`0x3D` read `0x00`, `0x40` read `0xFF`, and `0x41` read `0xFC`. These are raw register observations only, not a conclusive PMU/battery verdict.

### Diagnostic sketch

File: `TBeam_Supreme_ReadOnly_Diagnostic.ino`

- Scans I²C and reads AXP2101 registers without writing PMU configuration.
- Serial Monitor: 115200 baud, Newline line ending.
- Commands: `help`, `scan`, `status`, `raw`, `dump`, `dump 00 20`, `watch 10`, `json`.
- This sketch intentionally avoids battery discharge/load tests and charger configuration writes.

### PMU bus pin discrepancy to preserve

Some older diagnostic/reference material used GPIO17/18 as the PMU bus. The current project ZIP explicitly separates the buses:

- PMU: GPIO42/41
- OLED/peripheral I²C: GPIO17/18

Use the ZIP's current pin map as the working project assignment, but confirm it against the exact board revision. Do not casually merge the old 17/18 PMU wiring with the current two-bus design.

## 6. Motor and OLED Arduino bring-up

### Current goal

Run a short, controlled motor test through the Pololu DRV8838 while keeping the T-Beam OLED working. The OLED is intended to remain available during motor testing.

### Latest test-sketch behavior discussed

- OLED: SH1106 128×64, Arduino I²C pins GPIO17/18, assumed address `0x3C` in the test sketch (not confirmed; the Rust source probes `0x3D` and `0x3C`).
- Motor EN GPIO38, PH GPIO39, nSLEEP GPIO21.
- Motor is commanded by Serial Monitor commands `fwd`, `rev`, `stop`, `status` at 115200 baud with Newline selected.
- The discussed sketch used a short 1.5-second motor run timeout and PWM duty 160/255 (~63%).
- The sketch was intended to start with the motor stopped and not move automatically at boot.
- Encoder was not included in the current sketch.

### Compile problems encountered

Two different Arduino compile errors appeared in the recent attempts:

1. `Adafruit_GFX.h: No such file or directory` — the Adafruit GFX Library was not installed/available to the IDE. The SH110X library also needs to be installed through Library Manager with its dependencies.
2. An earlier captured compile log for `sketch_dec19a.ino` showed `analogWriteResolution(PWM_RESOLUTION)` failing because ESP32 Arduino core 4.0.0 declares `analogWriteResolution(uint8_t pin, uint8_t bits)`. The correct call for that core is `analogWriteResolution(MOTOR_EN, 8)` (or omit the call if using the default resolution).

The captured compile log identifies:

- ESP32 Arduino core: 4.0.0
- FQBN family: `esp32:esp32:esp32s3`
- Flash size: 8 MB
- PSRAM enabled
- USB CDC on boot enabled
- Upload speed: 256000

Do not assume the current combined OLED/motor sketch has successfully compiled or uploaded. The last confirmed result is that the motor did not move.

### Motor test status

- User reports motor did not move with the current code and the stated GPIO assignments.
- Earlier attempts also did not move the motor.
- User said the motor/gearbox is too strongly geared/locked to turn manually; do not keep asking them to hand-turn it.
- The motor's encoder connector has six pins, but its pinout/colors and voltage levels have not been confirmed.
- No confirmed measurement has yet been recorded for VCC at the driver, VIN/VM at the driver under load, nSLEEP logic level, EN PWM level, or OUT1/OUT2 differential voltage.
- No confirmed shared-ground check has been reported.

**Most important next hardware check:** verify the Pololu carrier's VCC logic pin is connected to T-Beam 3V3, VIN receives the external 5 V motor supply, and all grounds are common. A 5 V motor supply alone does not power the DRV8838 logic. The Pololu board has separate VIN/VM and VCC pins.

Do not continue repeated long motor commands while the motor is stalled. Use brief, current-limited tests and check the driver's temperature. Ensure the external supply can handle the motor's startup/stall current without exceeding the driver's ratings.

## 7. What is verified vs. what remains uncertain

### Known from user reports or source code

- Main board is a LILYGO T-Beam Supreme / ESP32-S3.
- USB-C powers the board and it can boot over USB.
- User measured the cell at about 4.2 V.
- Current PMU pin assignment in the Rust source is SDA42/SCL41.
- Current OLED bus assignment in the Rust source is SDA17/SCL18.
- Current motor control wiring reported by user is EN38, PH39, nSLEEP21.
- External motor supply reported as 5 V DC.
- Motor has not moved during the attempted tests.
- Original project is Rust and includes flight state, OLED, PMU, and LoRa modules.

### Not yet verified

- Exact T-Beam Supreme hardware revision.
- Correct physical PMU and OLED I²C addresses on this board.
- Which PMU ALDO rail powers each onboard peripheral on this exact revision.
- Battery connector / VSYS power-path fault status.
- Exact power-button circuit behavior.
- Whether DRV8838 VCC is connected to 3.3 V.
- Whether all grounds are common.
- Actual VIN/VM and VCC voltages at the driver while powered.
- Motor winding/connector mapping and motor stall current.
- Encoder wire colors, pinout, and signal voltage.
- Whether the combined Arduino sketch currently compiles and whether OLED initialization succeeds.
- Whether GPIO38, GPIO39, and GPIO21 are free of conflicts on the exact board revision and project configuration.

## 8. Recommended next steps (in order)

### A. Finish the DRV8838 wiring check before another upload

1. Power everything off.
2. Check the exact Pololu carrier labels and connect external 5 V to **VIN** (Pololu's recommended motor-supply input).
3. Connect **VCC** to T-Beam **3V3**.
4. Connect driver GND, T-Beam GND, and external supply negative together.
5. Keep motor leads on OUT1 and OUT2.
6. Keep EN=GPIO38, PH=GPIO39, nSLEEP=GPIO21 as currently wired.
7. Before another motor command, measure VCC-to-GND and VIN-to-GND at the driver. Confirm nSLEEP is high during the test.

### B. Resolve the Arduino build once

1. Install `Adafruit GFX Library` and `Adafruit SH110X` using Arduino IDE Library Manager if using the Adafruit-based test sketch.
2. Ensure ESP32 core 4.0.0 code calls `analogWriteResolution(MOTOR_EN, 8)` rather than the one-argument form.
3. Click Verify before uploading; do not repeatedly upload code that has not compiled.
4. Keep the OLED and motor test in the same sketch as requested.
5. If the display remains blank, scan GPIO17/18 for both `0x3C` and `0x3D` before changing other code.

### C. Diagnose motor outputs with brief tests

1. Use a short pulse only; stop if the driver or motor heats rapidly.
2. Check EN, PH, and nSLEEP at the driver pins while a command is active.
3. Measure OUT1-to-OUT2 differential voltage during the pulse.
4. If VCC, VIN, shared ground, nSLEEP, and EN are all correct but there is no output, inspect the carrier, solder joints, motor wiring, and possible driver protection/fault behavior.
5. Confirm the motor's rated voltage and stall current before increasing PWM or test duration.

### D. Return to the Rust flight-computer project

1. Verify the PMU and OLED buses/addresses on the physical board.
2. Confirm the PMU rail mapping before depending on `power_on_all()`.
3. Verify OLED initialization and radio initialization independently.
4. Add real IMU and barometer drivers; replace the zero-valued `SensorSample::default()`.
5. Add a deliberate and safe arming mechanism and validate the state machine with recorded/simulated sensor traces.
6. Build and flash using the Rust toolchain/`espflash`, separately from the Arduino diagnostics.
7. Integrate the motor only after its electrical operation and intended role are clearly defined; the current Rust repository contains no motor-driver module.

## 9. Project files referenced

- `flight-computer-2026-27-main.zip` — original Rust source repository.
- `TBeam_Supreme_ReadOnly_Diagnostic.ino` — read-only AXP2101 / I²C diagnostic sketch.
- `Pasted text.txt` — earlier single-file PMU diagnostic sketch/reference.
- `reference for airc.txt` — extensive PMU diagnostic reference material; includes older/contradictory pin and register assumptions, so treat it as reference rather than authoritative hardware truth.
- `Pasted text(1).txt` — Arduino build log showing ESP32 core 4.0.0 and the `analogWriteResolution` argument error.

## 10. External technical references

- Pololu DRV8838 carrier product and wiring guide: https://www.pololu.com/product/2990
- TI DRV8838 datasheet: https://www.ti.com/lit/ds/symlink/drv8838.pdf

---

## Current project status in one sentence

The Rust flight-computer framework exists (flight-state logic, SH1106 OLED, AXP2101 power/telemetry, and SX1262 LoRa), but it still needs real flight sensors and hardware validation; separately, the T-Beam's PMU/battery path remains under investigation and the DRV8838 motor has not yet moved, with VCC logic power and common ground the first things to verify.
