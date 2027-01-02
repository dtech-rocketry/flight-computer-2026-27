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

## Optional bench recorder

Recorder support defaults off. To compile it locally, create an empty
FlightComputerSim/EnableRecorder.h and rebuild. Remove the header to
disable it. CI checks both builds and packages only the unpaired default.
The generated FastWire.h comes from telemetry-protocol.

With the feature enabled, the sketch attempts to mount an existing LittleFS
partition without formatting. Check the partition layout and available space
before bench use. In idle with motor and automation off, send `log` over
the local serial console to inspect status and file names. Send `log 1`
to print flight-1.csv and save the lines between the CSV markers. This
interface has no erase or remote download command.

The worker records live ARMED through LANDED samples at a nominal 10 Hz
plus state changes. It skips simulation and bypass, retains previous files
and stops writing after a detected write error. The dropped counter is
cumulative since boot. Queueing separates writes from the control loop,
but internal flash operations can still stall execution. A power loss can
truncate the final records. Verify timing under sustained writes, recovery
after interruption and behavior on a full partition before considering
use outside a bench setup. Do not enable on an unverified flight build.

## Build identification and synthetic telemetry

Both sensor bypass and simulation now set the synthetic marker on fast
and slow telemetry, including the local USB status line. The optional field
after fc-2 carries a twelve-character source commit ID in CI. Local builds
report local unless BuildId.h defines DARC_BUILD_ID as a quoted string.
This is a diagnostic field. The marker does not authenticate a sender.
