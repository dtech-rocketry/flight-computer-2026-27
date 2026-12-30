# T-Beam Supreme Flight Computer — Arduino Simulator + Web Ground Station

Everything in this folder builds on the working PMU diagnostic, motor test and the Rust firmware pin map in the reference.

| Path | What it is |
|---|---|
| `FlightComputerSim/FlightComputerSim.ino` | Main Arduino sketch: full flight computer bring-up + flight-state machine + physics simulator + encoder/motor control |
| `GroundStation/index.html` | Website ground station (single self-contained file): **Flight Monitor** page + **Test Bench** page |
| `GroundStation/src/` | Website source (`template.html`, `style.css`, `app.js`) + `build.js` (inlines everything into `index.html`) + `test.js` (30 unit tests for the pure logic) |
| `LoRaReceiver/LoRaReceiver.ino` | Optional sketch for a 2nd T-Beam that receives the LoRa telemetry and feeds the same website over USB |

Website maintenance (optional, only if you edit the source): `node GroundStation/src/build.js` rebuilds `index.html`; `node GroundStation/src/test.js` runs the logic tests (30 checks: chart scaling, telemetry/LoRa/GPS parsing, diagnostics grading, encoder math, demo mission).

Board settings used (Arduino IDE): **ESP32S3 Dev Module**, `CDCOnBoot=cdc`, `PartitionScheme=huge_app`, libraries **Adafruit SH110X / GFX / BusIO** and **RadioLib**. `arduino-cli` FQBN used to build/flash:
`esp32:esp32:esp32s3:CDCOnBoot=cdc,PartitionScheme=huge_app`

---

## 1. Open the ground station (website)

Just double-click **`GroundStation/index.html`** (opens in Edge/Chrome — no server, no .bat, no .exe, no install; HTML/CSS/JS are all in that one file and can be copied anywhere).

* Click **Connect USB** and pick the flight computer's port (COM8 here). The page uses Edge/Chrome Web Serial at 115200 baud; verified that Web Serial is available when opened from `file://`.
* **Demo Mode** button runs a repeating simulated 140 m flight entirely in the browser (no hardware) so you can see both pages working.
* Direct page links: `index.html#demo` opens Demo Mode, `index.html#bench` opens the Test Bench, `index.html#bench-demo` loads synthetic example results on the Test Bench (clearly labelled preview data, no hardware queried).
* Use a Chromium browser (Edge or Chrome) on desktop for USB - Firefox/Safari do not support Web Serial (Demo Mode still works there).
* The layout is fully responsive (desktop 3-column grid -> tablet -> phone) and the chart scales automatically from 10 m to 100+ km with 30 s / 60 s / Full-flight windows.

### Page 1 - Flight Monitor
* State hero: big colour-coded state word, 6-phase progress stepper (IDLE -> ARMED -> BURN -> COAST -> DESCENT -> LANDED), source/via chips (LIVE/SIM, USB/LoRa), time in state, FC uptime, and a stale-telemetry warning if packets stop for more than 3 s.
* Six KPI tiles: altitude, apogee, vertical speed (derived from consecutive samples, only when dt is sane), vertical acceleration, battery (SOC bar, or "USB power / no battery"), LoRa TX/RX + errors/RSSI/SNR.
* Altitude chart: altitude line with area fill, dashed apogee marker, current-point label, nice-number axes, DPR-aware canvas, rAF-throttled redraw, clear button.
* Vehicle systems rail: health chips + details for IMU, barometer, GNSS (fix, satellites, altitude, lat/lon), encoder/motor, PMU power rails and radio counters with an RSSI bar meter.
* Event log (state transitions, commands, LoRa RX, warnings) with **Download CSV** (25 columns, matches telemetry fields) and Clear.
* Command console with history (Arrow Up/Down), 16 quick buttons and a hint line.

### Page 2 - Test Bench
* **Run All Diagnostics** - sends `status`, `scan`, `sensors`, `onboard`, `enc` and grades 9 checks PASS / WARN / FAIL / INFO with details, a summary counter chip and expandable raw output (copy/clear):
  AXP2101 PMU (rails + battery state + TS temp), I2C device scan, SH1106 OLED, BME280, QMI8658 IMU (SPI, with the faulty `WHO_AM_I=0x3E` signature explained), SX1262 LoRa, GNSS, encoder (pulse status) and the motor driver note.
* **Motor + Encoder Accuracy Bench** - set PWM, run time (ms), trials, counts/rev, reverse pass. Each trial resets the encoder, spins the motor for the set time (firmware auto-stops it), then reads `[ENC]`. Progress bar during the run; table shows counts, revolutions, mean RPM, deviation from the forward mean and note; summary gives mean, stdev, range spread %, mean revolutions, mean speed, forward/reverse ratio and a PASS/WARN/FAIL verdict. PASS needs pulses, <=15 % forward range spread and (if reverse enabled) forward/reverse counts within 15 %. **Export test CSV** saves parameters, trials and verdict.
* **Flight software + LoRa tests** - FSM injection buttons (ARM on pad -> Burn -> Coast -> Descent -> Landed -> Reset; each step moves the real FSM), simulated flights (40 / 150 / 500 m), LoRa TX test / RX info / re-init, telemetry on/off/1 Hz, and **sensor bypass**: while ON, live states (ARMED..DESCENT) are fed the synthetic `setfake` sample instead of the real sensors; IDLE and LANDED are never fed, so readings stay clean until you arm.
* Action buttons are locked while a diagnostic or encoder run is in progress (STOP motor stays always available); toasts notify connect/disconnect, test completion and errors.

---

## 2. Firmware: `FlightComputerSim`

### Hardware brought up (verified on this board)
| Subsystem | Bus / pins | Result on this board |
|---|---|---|
| AXP2101 PMU | I2C GPIO42/41, addr 0x34, chip id 0x4A | OK. Rails ALDO1–4 set to 3.3 V & enabled (ALDO1 = BME/OLED/MAG, ALDO2 = sensor, ALDO3 = radio, ALDO4 = GPS). ADC ch 0x30 = 0x1D. VBUS 5.09 V, VSYS 5.09 V detected; **no battery connected** (`batt=0`, SOC = n/a). |
| SH1106 OLED 128×64 | I2C GPIO17/18, 0x3C | OK, 500 ms refresh |
| BME280 | I2C GPIO17/18, 0x77 | OK (pressure + temperature, ISA altitude) |
| QMC6310 magnetometer | I2C 0x1C | detected (driver not implemented) |
| PCF8563 RTC | PMU bus 0x51 | detected (not used) |
| SX1262 LoRa | SPI NSS 10, SCK 12, MISO 13, MOSI 11, RST 5, BUSY 4, DIO1 1 | OK, 915 MHz SF7 BW500 CR4/8 preamble 8 +20 dBm, RadioLib 8.0.0 |
| GNSS (L76K) | UART GPIO9 (RX) / GPIO8 (TX) @ 9600 | OK - NMEA streaming, **3D fix confirmed outdoors** (12 sats, GGA quality 1-2, altitude ~125 m) |
| QMI8658 IMU | **SPI** CS 34, SCK 36, MISO 37, MOSI 35 (INT 33) | **FAIL — see note below** |
| DRV8838 motor | **EN GPIO39 (PWM), PH GPIO38, nSLEEP held high on carrier (GPIO21 has no effect)** - verified with `mpins2` | Works: analogWrite PWM 120/160/220/255 gives smooth speed (945/1260/1866/2233 counts per 800 ms), Fwd = PH HIGH (+counts), Rev = PH LOW (-counts), auto-stop timeout |
| Quadrature encoder | **A = GPIO2, B = GPIO48** (found automatically by `encscan`/`encpoll` while spinning by hand) | Works: 4x quadrature via change interrupts. PWM 160, 800 ms -> +1275/+1351 counts forward, -1448/-1476 reverse; live speed 198.9 rpm reported mid-run at cpr 528 |

### IMU finding (important)
The QMI8658 is on its **own SPI bus**, not I2C. On this board it behaves exactly like the report in [LilyGO-LoRa-Series issue #327](https://github.com/Xinyuan-LilyGO/LilyGo-LoRa-Series/issues/327): `WHO_AM_I` (reg 0x00) reads **0x3E** instead of 0x05, register writes do not stick, and soft reset does nothing — the same signature as a faulty/unsupported QMI8658A on some T-Beam Supreme units. LilyGO's advice there was to flash their factory test firmware (`Failed to find QMI8658 - check your wiring!`) and contact the seller for replacement. Until then use the simulator (`sim`) or bypass mode in the Test Bench; live FSM without IMU will read 0 g and cannot detect launch.

### Motor on startup
* `setup()` calls `motorSafeInit()` **first**: `nSLEEP` low, `EN` low, `PH` low — before Serial or any sensor init.
* `motorStop()` also detaches PWM (`analogWrite(EN,0)` then `pinMode(EN, OUTPUT)` + `digitalWrite(EN, LOW)`) and holds EN, PH and nSLEEP as static LOW GPIOs, so a timeout, landing or STOP command always ends in a hard stop.
* `motorAuto` defaults to **off**; the motor only spins from a manual command, a test button, or auto mode if enabled.
* If the motor still twitches during the first milliseconds of power-up, add **10 kΩ pull-down resistors from EN and PH to GND** (the Pololu DRV8838 carrier has a pull-up on nSLEEP, so the driver is awake until GPIO21 is driven low; EN/PH float while the ESP32 boots). Never drive the motor from a signal the ESP32 has not initialised.

### Flight state machine (from the Rust reference)
`IDLE → ARMED → BURN → COAST → DESCENT → LANDED`, 5 consecutive qualifying samples per transition:
* ARMED → BURN when vertical accel (1 g removed) > 2.0 g
* BURN → COAST when accel < 0.5 g
* COAST → DESCENT when altitude < peak − 1.0 m
* DESCENT → LANDED when |accel| < 0.2 g and altitude < 2.0 m
* IDLE and LANDED hold. Thresholds and debounce are tunable with `thr <burn|coast|apogee|land_a|land_alt|deb> <value>`.

Physics simulator: `sim [pad_s] [burn_s] [apogee_m]` (default 1 1 150) models pad idle, constant-thrust burn solved for the requested apogee, ballistic coast, chute-limited descent (~8 m/s) and touchdown; emits a SensorSample every 20 ms. Verified: `sim 1 1 40` → ARMED→BURN→COAST→DESCENT→LANDED, apogee ~38.8-42.9 m. If the requested profile's burn acceleration is at or below the burn threshold the sketch prints a `[SIM] WARNING` that the FSM will not leave ARMED.

Live FSM test path: `inject armed [n]` moves IDLE→ARMED and feeds pad samples; `inject burn|coast|descent|landed|freefall|idle [n]` feeds n synthetic samples (default debounce+2) through the real FSM; `inject idle` returns to IDLE. Verified: ARMED → BURN → COAST → DESCENT → LANDED → IDLE.

Sensor bypass: `bypass on` + `setfake <g> <alt_m>` feeds that synthetic sample to the FSM **only while it is in a live state (ARMED..DESCENT)**; IDLE and LANDED are never sampled, so the displayed accel/altitude stay untouched until you `arm`. Verified: after `setfake 3 50`, `bypass on`, `arm` the FSM moved ARMED→BURN on the 3 g sample; `reset` returns to clean 0.00 g / 0.0 m.

`imuzero` stores the zero-g bias (`average Z - 1 g`), so at rest the reported vertical accel is 0.00 g (earlier it would have double-subtracted gravity).

### Serial commands (115200 baud)
```
help status scan onboard sensors
sim [pad_s burn_s apogee_m]   arm   reset   inject <armed|burn|coast|descent|landed|freefall> [n]
altitude <m>   imuzero   bypass on|off   setfake <g> <alt_m>   thr <name> <value>
lora   tx <text>   tele on|off|rate <ms>   rx
m fwd|rev|stop [ms]   m auto on|off   m pwm <0-255>
enc [reset|cpr <n>|inv on|off]
imureg <reg>   imuw <reg> <val>
```

### USB telemetry line (consumed by the website)
`$FC,state,src,accel_g,alt_m,peak_m,vbat,vbus,vsys,soc,uptime_ms,imuOk,bmeOk,loraOk,tx,txerr,rx,rssi,snr,state_ms,debounce,enc_count,enc_rpm,motorOn`

### LoRa telemetry payload (air)
`FC,state,src,accel_g,alt_m,peak_m,vbat,vbus,soc,uptime_s` — same 915 MHz / SF7 / BW500 / CR4/8 / sync 0x12 settings as the reference. The board listens between transmissions; any packet it hears is printed as `[LORA RX] #n RSSI x dBm SNR y dB ...: payload` and parsed by the website. **LoRa ground-station path:** flash `LoRaReceiver.ino` on a second T-Beam, connect it over USB, pick its port in the website — received packets are converted to `$FC,...` lines automatically.

---

## 3. Safety / wiring notes
* **Antenna must be attached to the SX1262 before transmitting** (the sketch transmits a telemetry packet at boot).
* DRV8838: external 5 V motor supply to **VIN**, logic **VCC to T-Beam 3V3**, **common GND**, motor across OUT1/OUT2. Never put 5 V on an ESP32 GPIO.
* Encoder outputs must be 3.3 V-safe (or level-shifted); GPIO2/GPIO3 use internal pull-ups; common GND.
* Battery readings are only valid with a cell connected; the board currently reports `batt=0` on USB alone, so SOC is shown as n/a.

---

## 4. Validation performed (this round)

* **Website logic:** `node GroundStation/src/test.js` -> 30/30 pass (chart scaling across 10 m..100 km and empty/tiny/short series; full, legacy and compact telemetry parsing incl. vspd rules, bounds and reboot detection; CSV columns; LoRa RX line; GPS GGA/RMC/GSV no-fix/fix/hemispheres; diagnostics grading against a real board capture and a healthy synthetic capture; encoder statistics incl. FAIL/WARN/PASS and CSV; demo mission state order, apogee accuracy, restart and NaN checks).
* **Website in a real browser (Edge headless):** opened `index.html#demo` from `file://`; DOM checks confirmed state badge `COAST`, altitude/apogee readings, KPI tiles, stepper steps marked done/active, event-log rows, `Web Serial ready`, and chart info `y-max 200 m`; screenshots reviewed at 1500 px, 1440 px, 900 px and ~500 px widths for layout/scaling; `#bench-demo` preview verified the diagnostics table, encoder trial table and PASS verdict rendering.
* **Firmware on hardware (COM8):** status / I2C scan / sensors / PMU register dump / encoder query; GPS showed a 3D fix; `sim 1 1 40` -> ARMED -> BURN -> COAST -> DESCENT -> LANDED with peak 38.8 m; `tx LIVE_TEST` returned OK and telemetry TX/RX counters advanced; `lora` re-init OK; `m fwd 250` auto-stopped; FSM injection sequence ARMED -> BURN -> COAST -> DESCENT -> LANDED -> IDLE; bypass (`3 g / 50 m`) + `arm` moved ARMED -> BURN and `reset` returned to 0.00 g / 0.0 m.
* **Parser vs live capture:** all 27 `$FC` telemetry lines captured from the board parsed (0 rejected), all `[ENC]` replies parsed, GPS sentences produced `GPS: FIX (1) · 12 sats`.
* **Not verifiable in software:** encoder pulses (no encoder wired to GPIO2/3), physical motor direction/travel, LoRa over-the-air reception (needs a second radio), and the faulty QMI8658 IMU.

---

## 5. Encoder + motor pin discovery (final)

The encoder was **not** on GPIO2/3. A GPIO sweep (`encscan` / `encpoll`) that polls every safe GPIO while the shaft turns found it on **GPIO2 + GPIO48** (17,778 edges each at ~1.5 kHz when spun by hand). Firmware: `PIN_ENC_A 2`, `PIN_ENC_B 48`.

The motor driver labels in the original motor test sketch had EN and PH swapped for this hardware. The `mpins` / `mpins2` probes (using encoder pulses as the "it turned" sensor) proved:
* **EN = GPIO39** - the only pin that switches the motor; PWM on GPIO39 controls speed (use Arduino `analogWrite()`; low-level `ledcAttach()/ledcWrite()` on this pin gave only a twitch).
* **PH = GPIO38** - direction (HIGH = positive encoder counts / forward, LOW = reverse).
* **nSLEEP** is held high by the carrier pull-up; GPIO21 has no effect (kept LOW at rest, HIGH while running).

Two software bugs were also fixed during this test:
1. `loop()` compared the motor timeout against a stale `now`, so a command-started motor could be stopped in the same loop iteration by an unsigned underflow (`motorStart > now`). Now a fresh `millis()` is used (`tnow`).
2. Reading the EN pad with `digitalRead()` after `analogWrite()` re-routed the pin and killed the PWM. The readback loop was removed.

Verified on COM8 at PWM 160, 800 ms runs: FWD +1275 / +1351 counts, REV -1448 / -1476 counts; mid-run `[ENC]` reports `rpm=198.86 dir=1` at the default 528 counts/rev. Set "Counts / rev" in the website Test Bench to your encoder's real value (e.g. PPR x gear ratio x 4).

New diagnostic commands: `encscan [ms] [pwm]` (GPIO sweep, pwm 0 = spin by hand, also probes 21/38/39), `encpoll [ms] [pwm]`, `mpins`, `mpins2`, `mspin [ms]` (static 100% drive), `maw <pwm> <ms>` (analogWrite test).
