## Setup

#### linux:

Run the following command to source the script from your home directory:

```bash
. $HOME/export-esp.sh
```

## Build & Deploy

#### linux:

run the following command to build the project into releases:

```bash
cargo build --release
```

run the following command to run the release on the board
```bash
cargo run --release
```

run the following command to flash the release onto the board:

```bash
espflash flash --monitor target/xtensa-esp32s3-none-elf/release/flight-computer-2026-27
```

## Project layout

- `src/` — the Rust flight-computer firmware (this is the main deliverable).
- `docs/project-recap.md` — consolidated hardware/pinout notes, PMU/battery
  troubleshooting, and motor bring-up status. Read this first for current
  hardware state and open questions.
- `docs/pmu-diagnostic-reference.txt` — older AXP2101/PMU diagnostic reference
  material; treat as background, not authoritative.
- `hardware/arduino/motor-test/` — standalone Arduino sketch used to bring up
  the Pololu DRV8838 motor driver + OLED. Not yet integrated into the Rust
  firmware; motor has not been confirmed to spin (see project recap, §6).
- `hardware/arduino/lora-ground-receiver/` — Arduino sketch for a second
  ESP32+SX1262 board that receives this project's LoRa telemetry and forwards
  it over USB serial to the ground-station tool below.
- `hardware/arduino/flight-computer-sim/` — Arduino sketch that simulates
  flight telemetry over LoRa, for testing the ground receiver/station without
  a real flight.
- `tools/ground-station/` — browser-based ground station dashboard
  (`index.html`) that displays telemetry forwarded from the LoRa receiver.
