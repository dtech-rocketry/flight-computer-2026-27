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

## FlightComputerSim pad zero and fast v2

Update the ground station and dashboard first. Fast frames now use FA 58 with
full-range board rotations and a rolling sequence number. Older receivers can
still see the periodic ASCII sensor data.

Radio pad zero is off by default. From launch-dashboard run
`python pad_radio.py ../flight-computer-2026-27/FlightComputerSim` once,
then build this sketch with Arduino ESP32 3.2.0, RadioLib 8 and Adafruit SH110X.
Keep PadKey.h, the dashboard key and any paired binaries private.
The ground station needs no key. Verify on an inert assembly with the motor
disconnected. Only use live IDLE, with motor automation disabled. The combined
operation checks motion before recalibrating. Check actual readback on all axes
and altitude. A timeout leaves the outcome unknown. Bench validation is pending.
