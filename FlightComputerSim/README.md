# FlightComputerSim — T-Beam Supreme flight computer (Arduino)

Arduino sketch that runs on the **LilyGO T-Beam Supreme (ESP32-S3)**: IMU (QMI8658A on SPI),
BME280 barometer, GNSS, AXP2101 PMU, SH1106 OLED, DRV8838 motor driver + encoder, and the
SX1262 LoRa radio (`RadioLib`).

Open `FlightComputerSim.ino` in the Arduino IDE (or compile with `arduino-cli`).

## Build / flash

Board settings: **ESP32S3 Dev Module**, `CDCOnBoot=cdc`, `PartitionScheme=huge_app`.
Libraries: **RadioLib**, **Adafruit SH110X**, **Adafruit GFX**, **Adafruit BusIO**.

```
esp32:esp32:esp32s3:CDCOnBoot=cdc,PartitionScheme=huge_app
```

```sh
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc,PartitionScheme=huge_app FlightComputerSim
arduino-cli upload  -p COM8 --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc,PartitionScheme=huge_app FlightComputerSim
```

Serial console (USB CDC, 115200) echoes `$FC,...` debug lines at 2 Hz. USB-CDC writes never block
(`Serial.setTxTimeoutMs(0)`), raw NMEA echo is off by default (`gpslog on` to enable).

## LoRa link (must match the XIAO ground station)

- **915 MHz, SF6, 500 kHz BW, CR 4/5, preamble 8, sync `0x12`, explicit header, CRC on**
- **+22 dBm TX power** (SX1262 maximum)
- **50 Hz compact binary frames** (17 bytes, little-endian):

  `[0]=0xFA [1]=0x57 [2]=state [3..6]=uptime_ms u32 [7..8]=alt_dm i16 [9..10]=peak_dm i16
   [11..12]=accel_mg i16 [13]=roll i8 [14]=pitch i8 [15]=yaw i8 [16]=flags`

  `flags`: bit0 IMU ok, bits1-2 GPS fix, bit4 LoRa ok, bit5 idle. `alt_dm` is the barometric
  distance from the pad zero point in 0.1 m steps.
- **2 Hz full ASCII frame** (29 fields after `FC`): state, source, vertical accel, distance from
  pad, peak, battery V, VBUS V, SOC %, uptime s, baro m, temp C, pressure hPa, GPS fix, sats,
  view, lat, lon, GPS alt, VSYS V, imu/bme/pmu/lora ok, encoder count, motor on,
  roll_deg, pitch_deg, yaw_deg.

The ground station (`dtech-rocketry/ground-station`, branch `gooby`) decodes both and forwards
the fast frame as `$F,uptime_ms,state,alt_m,peak_m,accel_g,roll,pitch,yaw,rssi_dbm,snr_db,flags`.

## Attitude / calibration

- Attitude is a complementary filter at ~50 Hz, relative to the pose captured by `calibrate`
  (or at boot / `attreset`).
- Raw telemetry axes: `roll_deg` = rotation about body **X** (accel `atan2(ay, az)` + gyro `gx`),
  `pitch_deg` = about body **Y** (`-atan2(ax, sqrt(ay²+az²))` + gyro `gy`),
  `yaw_deg` = integrated gyro `gz` about body **Z** (the rocket's longitudinal axis).
  The launch dashboard displays them in rocket convention (roll = FC `yaw_deg`).
- `calibrate` (also reachable from the dashboard's **Calibrate** button via the bridge
  `POST /command {"action":"zero"}`): averages ~150 accel+gyro samples → gyro bias, resting
  up-vector (`|g|` sanity check), attitude trim to 0/0/0, and barometric pad zero so altitude
  reads **distance from pad**. Takes ~0.8 s; keep the board still.
- Accelerometer is ±8 g, gyro ±512 dps, QMI8658A samples are decoded little-endian; `CTRL1`
  is read-modify-written (`|= 0x40` → `0x60`) to avoid the chip-bricking errata
  (WHO_AM_I 0x3E, LilyGO issue #327).

## Serial commands (selected)

`help`, `status`, `scan`, `sensors`, `onboard`, `sim`, `arm`, `reset`, `inject <state> [n]`,
`altitude <m>`, `calibrate`, `imuzero`, `attreset`, `fast on|off|rate <ms>`,
`gpslog on|off`, `bypass on|off`, `setfake <g> <alt>`, `thr <name> <v>`,
`lora`, `tx <text>`, `tele on|off|rate <ms>`, `rx`, `m fwd|rev|stop [ms]`,
`m auto on|off`, `m pwm <n>`, `enc [reset|cpr n|inv on|off]`, `imureg <reg>`,
`imuw <reg> <val>`, `imufix`, `imudbg`.
