/* =====================================================================
 * T-Beam Supreme - Flight Computer Simulator / Integrated Bring-up Test
 * ---------------------------------------------------------------------
 * One sketch that brings up EVERY subsystem of the flight computer and
 * runs the flight state machine from the Rust reference firmware, with
 * a built-in physics simulator so complete flights can be tested on the
 * bench without launching anything.
 *
 *   subsystems : AXP2101 PMU, SH1106 OLED, SX1262 LoRa (TX + RX),
 *                BME280 barometer (0x76/0x77), QMI8658 IMU (0x6A/0x6B),
 *                DRV8838 motor driver (EN=38, PH=39, nSLEEP=21),
 *                optional satellite/GPS UART (echoed to serial)
 *   flight FSM : IDLE -> ARMED -> BURN -> COAST -> DESCENT -> LANDED
 *                (thresholds & 5-sample debounce from the reference)
 *
 * BOARD / LIBRARY SETTINGS
 *   Board           : ESP32S3 Dev Module (esp32:esp32:esp32s3:CDCOnBoot=cdc)
 *   Libraries       : Adafruit SH110X (+ Adafruit GFX, BusIO) - installed
 *                     RadioLib by Jan Gromes (LoRa)            - install
 *   No PMU library needed - raw AXP2101 register access, as in the
 *   working diagnostic sketch in the reference.
 *
 * ---------------------------------------------------------------------
 * SERIAL COMMANDS (115200 baud, end with newline)
 *   help                 list commands
 *   status               one-shot status of every subsystem
 *   scan                 rescan I2C buses + radio presence
 *   onboard              raw AXP2101 register dump + voltage readback
 *
 *   SIMULATION (works with NO sensors attached)
 *   sim                  start a simulated flight (IDLE->ARMED->...->LANDED)
 *   sim <pad_s> <burn_s> <apogee_m>
 *                        custom profile (defaults 1.0 1.0 150)
 *   arm                  arm / disarm when NOT simulating (needs sensors)
 *   reset                back to IDLE, clear peak
 *   inject burn|coast|descent|landed|idle|freefall   push synthetic samples
 *                        through the live FSM for N samples (inject <state> [n])
 *
 *   SENSORS
 *   sensors              read IMU + barometer once, print values
 *   altitude <m>         set baseline pressure so current pressure reads <m>
 *   imuzero              zero the IMU accelerometer bias (level, at rest)
 *   bypass on|off        if a sensor is missing, use simulated values
 *                        instead so the FSM can still be exercised
 *   thr <name> <value>   name = burn coast apogee land_a land_alt deb
 *   setfake <g> <alt_m>  values used by bypass when a sensor is missing
 *
 *   RADIO
 *   lora                 re-init radio
 *   tx <text>            send a text broadcast
 *   tele on|off|rate <ms>   telemetry broadcast on/off/interval
 *   rx                   show last received packet (radio is always listening
 *                        between transmissions)
 *
 *   MOTOR (DRV8838, OFF at boot - motorSafeInit() runs first)
 *   m fwd|rev|stop [ms]  manual spin (default 1500 ms, auto-stop)
 *   m auto on|off        auto recovery motor on arming / landing
 *   m pwm <0-255>        manual speed for fwd/rev
 *   enc [reset|cpr n|inv on|off]   encoder status / config (A=GPIO2, B=GPIO48)
 *   imureg <reg> / imuw <reg> <val>  raw QMI8658 SPI register access (debug)
 *
 * GROUND STATION: ../GroundStation/Launch Ground Station.bat (website,
 *   Flight Monitor + Test Bench pages; USB now, LoRa via LoRaReceiver.ino).
 *   Telemetry for it: "$FC,state,src,accel,alt,peak,vbat,vbus,vsys,soc,
 *   uptime_ms,imu,bme,lora,tx,txerr,rx,rssi,snr,state_ms,debounce,
 *   enc_count,enc_rpm,motorOn"
 *   LoRa telemetry (XIAO ground station): "FC,state,src,accel,alt,peak,vbat,
 *   vbus,soc,uptime,baro_m,temp_c,press_hpa,gps_fix,gps_sats,gps_view,lat,
 *   lon,gps_alt,vsys,imu_ok,bme_ok,pmu_ok,lora_ok,enc_count,motor_on"
 * ===================================================================== */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <RadioLib.h>
#include "PadRadio.h"
#include "FastWire.h"
#if __has_include("BuildId.h")
#include "BuildId.h"
#endif
#ifndef DARC_BUILD_ID
#define DARC_BUILD_ID "local"
#endif
#include "Recorder.h"

/* ---------------------------------------------------------------------
 * PIN MAP - from the Rust firmware pin map + user-confirmed motor wiring
 * (config.bat presence bit test follows the PMU diagnostic in reference)
 * ------------------------------------------------------------------- */
#define PIN_OLED_SDA   17      // peripheral I2C: OLED + sensors
#define PIN_OLED_SCL   18
#define PIN_PMU_SDA    42      // dedicated PMU/RTC bus (reference pin map)
#define PIN_PMU_SCL    41
#define PIN_PMU_IRQ    40

#define PIN_LORA_BUSY   4
#define PIN_LORA_NSS   10
#define PIN_LORA_MOSI  11
#define PIN_LORA_SCK   12
#define PIN_LORA_MISO  13
#define PIN_LORA_RST    5
#define PIN_LORA_DIO1   1

/* Motor wiring auto-detected with mpins/mpins2 (encoder counts as spin sensor):
 *   EN (PWM enable) = GPIO39      PH (direction) = GPIO38
 *   nSLEEP = carrier pull-up (GPIO21 has no effect on this wiring)
 * The earlier labels had EN=38 / PH=39 swapped, which is why the motor only
 * ever ran full speed or not at all from software. */
#define PIN_MOTOR_EN    39      // DRV8838 EN  (PWM)  - verified
#define PIN_MOTOR_PH    38      // DRV8838 PH  (direction: HIGH = +counts) - verified
#define PIN_MOTOR_SLP   21      // DRV8838 nSLEEP (not effective here; kept LOW at rest, HIGH while running)

#define PIN_ENC_A        2      // quadrature encoder A (change to your wiring; 3.3V-safe only)
#define PIN_ENC_B       48      // quadrature encoder B (auto-detected: A=GPIO2, B=GPIO48 on this build)
#define ENC_CPR_DEFAULT 528     // encoder counts per output-shaft revolution (4x quadrature)

#define PIN_GPS_RX     9        // GNSS TX (board) -> ESP32 RX; set RX -1 to disable echo
#define PIN_GPS_TX     8        // GNSS RX (board) -> ESP32 TX
#define GPS_BAUD     9600

/* ---------------------------- tunables ---------------------------- */
#ifndef LORA_FREQ_MHZ
#define LORA_FREQ_MHZ  915.0    // reference: US band. Verify local rules.
#endif
#define LORA_SF        6        // SF6 + 500 kHz + CR 4/5: ~3.4x raw LoRa bitrate vs SF7 4/8
#define LORA_BW_KHZ    500.0f
#define LORA_CR        5        // 4/5 (fastest coding rate)
#define LORA_PREAMBLE  8
#define LORA_POWER_DBM 22
#define LORA_SYNC     0x12      // RadioLib private default (matches reference)
#define TELEM_RATE_MS  500      // reference telemetry/display cadence

#define AXP_ADDR       0x34
#define OLED_ADDR_1    0x3D     // Rust reference probes 0x3D then 0x3C
#define OLED_ADDR_2    0x3C
#define BME_ADDRS      0x76
#define IMU_SPI_SCK    36      // QMI8658 IMU is on its own SPI bus (not I2C!)
#define IMU_SPI_MISO   37
#define IMU_SPI_MOSI   35
#define IMU_SPI_CS     34
#define IMU_SPI_INT    33
#define IMU_ADDRS      0x6A     // optional MPU6050 I2C fallback address
#define IMU_ADDR_ALT   0x6B

#define REF_PRESSURE_HPA 1013.25f
#define MOTOR_SPEED_DEFAULT 160 // as in the working motor test (~63%)
#define MOTOR_PWM_HZ        1000   // DRV8838 EN via 20 kHz LEDC gave only a brief twitch; 1 kHz behaves like the original analogWrite test
#define MOTOR_TIMEOUT_DEFAULT 1500

/* -------------------------- flight FSM ---------------------------- */
enum FlightState : uint8_t { ST_IDLE, ST_ARMED, ST_BURN, ST_COAST, ST_DESCENT, ST_LANDED, ST_COUNT };
const char *STATE_NAME[ST_COUNT] = { "IDLE", "ARMED", "BURN", "COAST", "DESCENT", "LANDED" };

struct Thresholds {
  float burnG      = 2.0f;   // armed -> burn: vertical accel (g, 1g removed) > this
  float coastG     = 0.5f;   // burn -> coast: accel < this
  float apogeeDrop = 1.0f;   // coast -> descent: alt < peak - this (m)
  float landG      = 0.2f;   // descent -> landed: |accel| < this (g)
  float landAlt    = 2.0f;   // descent -> landed: alt < this (m)
  uint8_t debounce = 5;      // consecutive qualifying samples
};
Thresholds thr;

struct SensorSample {
  float accelGup;  // vertical accel, specific force minus gravity (g)
  float altM;      // altitude above pad (m)
  bool valid;
};

struct Flight {
  FlightState state = ST_IDLE;
  uint8_t count = 0;
  float peakAlt = 0;
  float accelGup = 0, altM = 0;
  uint32_t stateSince = 0;
  uint32_t transitions = 0;
  void reset() { state = ST_IDLE; count = 0; peakAlt = 0; accelGup = 0; altM = 0; stateSince = millis(); }
  void set(FlightState s) { if (s != state) { state = s; stateSince = millis(); transitions++; } count = 0; }
  // mirrors src/flight.rs logic
  void update(const SensorSample &s) {
    accelGup = s.accelGup; altM = s.altM;
    if (state == ST_COAST && s.altM > peakAlt) peakAlt = s.altM;
    FlightState next = state; bool goal = false;
    switch (state) {
      case ST_ARMED:   goal = s.accelGup > thr.burnG;              next = ST_BURN; break;
      case ST_BURN:    goal = s.accelGup < thr.coastG;             next = ST_COAST; break;
      case ST_COAST:   if (s.altM > peakAlt) peakAlt = s.altM;
                       goal = s.altM < peakAlt - thr.apogeeDrop;   next = ST_DESCENT; break;
      case ST_DESCENT: goal = fabsf(s.accelGup) < thr.landG && s.altM < thr.landAlt; next = ST_LANDED; break;
      default: break; // IDLE and LANDED hold
    }
    if (goal) { if (++count >= thr.debounce) set(next); }
    else count = 0;
  }
};
Flight flight;

/* --------------------------- simulator ---------------------------- */
struct Sim {
  bool active = false;
  float padS = 1.0f, burnS = 1.0f, apogeeM = 150.0f;
  float t = 0, v = 0, alt = 0;
  float burnAccel = 0;       // m/s^2 during burn phase
  float paraV = 8.0f;        // descent speed under chute (m/s)
  uint32_t lastMs = 0;
  SensorSample last = {0, 0, true};
} sim;

void simStart(float padS, float burnS, float apogeeM) {
  sim.padS = max(0.2f, padS); sim.burnS = max(0.2f, burnS); sim.apogeeM = max(10.0f, apogeeM);
  // Constant-thrust burn from rest to a burn-out speed that reaches apogeeM:
  //   h = v*t/2 (powered) + v^2/(2g)  =>  v^2 + g*t*v - 2*g*h = 0
  float g0 = 9.80665f;
  float vbo = (-g0 * sim.burnS + sqrtf(g0 * g0 * sim.burnS * sim.burnS + 8.0f * g0 * sim.apogeeM)) * 0.5f;
  sim.burnAccel = vbo / sim.burnS;     // constant accel from rest: v = a*t
  sim.t = 0; sim.v = 0; sim.alt = 0;
  sim.active = true;
  sim.lastMs = millis();
  flight.reset();
  flight.set(ST_ARMED);            // start at ARMED, on the pad
  Serial.printf("[SIM] start: pad %.2fs burn %.2fs apogee %.1fm (burn accel %.2f g)\n",
                sim.padS, sim.burnS, sim.apogeeM, sim.burnAccel / 9.80665f);
  if (sim.burnAccel / 9.80665f <= thr.burnG)
    Serial.printf("[SIM] WARNING: burn accel %.2f g <= burn threshold %.2f g - FSM will NOT leave ARMED. Increase apogee or shorten burn.\n",
                  sim.burnAccel / 9.80665f, thr.burnG);
}

// advance sim by (now - lastMs); returns true if a sample is produced (every 20 ms)
bool simStep(uint32_t now, SensorSample &out) {
  if (!sim.active) return false;
  if (now - sim.lastMs < 20) return false;
  float dt = (now - sim.lastMs) / 1000.0f; sim.lastMs = now;
  if (dt > 0.2f) dt = 0.2f;
  const float g = 9.80665f;
  float accel;                    // vertical accel, + up
  bool landed = (sim.alt <= 0.0f && sim.t > sim.padS + sim.burnS && sim.v <= 0.0f);
  if (sim.t < sim.padS) { accel = 0; sim.v = 0; sim.alt = 0; }
  else if (sim.t < sim.padS + sim.burnS) { accel = sim.burnAccel; }
  else if (landed) { accel = 0; }
  else {
    // Free-fall until the projected descent speed would exceed the chute
    // terminal speed, then hold that speed (chute deploy at ~0.9 * apogee).
    accel = -g;
    float altNext = sim.alt + 0.5f * (sim.v + (sim.v + accel * dt)) * dt;
    if (altNext < sim.apogeeM * 0.9f && sim.v + accel * dt < -sim.paraV) { accel = (-sim.paraV - sim.v) / dt; }
  }
  if (!landed) {
    float vNew = sim.v + accel * dt;
    float aNew = sim.alt + 0.5f * (sim.v + vNew) * dt;
    if (sim.t > sim.padS + sim.burnS && aNew <= 0.0f && vNew <= 0.0f) {
      aNew = 0; vNew = 0; accel = 0;      // touchdown: report 0 g specific force
    }
    sim.v = vNew; sim.alt = aNew;
  }
  sim.t += dt;
  // reading seen by the FSM: specific force = a - g  =>  pad reads 0 g, burn reads a/g
  out.accelGup = accel / g;
  out.altM = sim.alt;
  out.valid = true;
  sim.last = out;
  return true;
}

/* --------------------------- I2C devices -------------------------- */
TwoWire pmuBus = TwoWire(0);
TwoWire perBus = TwoWire(1);
HardwareSerial GPS(1);

bool pmuOk = false; bool oledOk = false; bool bmeOk = false; bool imuOk = false;
uint8_t oledAddr = OLED_ADDR_2, bmeAddr = BME_ADDRS, imuAddr = IMU_ADDRS;
Adafruit_SH1106G display(128, 64, &perBus, -1);

// --- PMU raw access ---
bool pmuRead(uint8_t reg, uint8_t *dst, size_t n) {
  pmuBus.beginTransmission(AXP_ADDR); pmuBus.write(reg);
  if (pmuBus.endTransmission(false) != 0) return false;
  if (pmuBus.requestFrom((uint8_t)AXP_ADDR, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) dst[i] = pmuBus.read();
  return true;
}
int pmuRead8(uint8_t reg) { uint8_t v = 0xff; return pmuRead(reg, &v, 1) ? v : -1; }
bool pmuWrite8(uint8_t reg, uint8_t v) {
  pmuBus.beginTransmission(AXP_ADDR); pmuBus.write(reg); pmuBus.write(v);
  return pmuBus.endTransmission() == 0;
}
void pmuSetBits(uint8_t reg, uint8_t mask, uint8_t val) { int r = pmuRead8(reg); if (r >= 0) pmuWrite8(reg, (r & ~mask) | (val & mask)); }
float pmuReadMv(uint8_t reg) { int h = pmuRead8(reg), l = pmuRead8(reg + 1); if (h < 0 || l < 0) return -1; return (float)(((h << 8) | l) & 0x3FFF); } // mV

struct PowerInfo { float vbat = 0, vbus = 0, vsys = 0, tempC = NAN; int soc = -1; bool batt = false, vbusIn = false; } pwr;

void pmuBegin() {
  pmuBus.begin(PIN_PMU_SDA, PIN_PMU_SCL, 400000);
  pmuBus.setTimeOut(50);
  int id = pmuRead8(0x03);
  pmuOk = (id == 0x4A);                    // AXP2101 chip ID
  if (pmuOk) {
    // T-Beam Supreme rail map (LilyGO hardware doc):
    //   ALDO1 = BME280 + OLED + MAG, ALDO2 = IMU/sensor, ALDO3 = Radio, ALDO4 = GPS
    // Voltages: 0x92..0x95 (ALDO1..4), 500 mV + 100 mV * value.  Enable: 0x90 bits 0..3.
    pmuSetBits(0x92, 0x1F, 28);   // ALDO1 3.3 V
    pmuSetBits(0x93, 0x1F, 28);   // ALDO2 3.3 V
    pmuSetBits(0x94, 0x1F, 28);   // ALDO3 3.3 V
    pmuSetBits(0x95, 0x1F, 28);   // ALDO4 3.3 V
    delay(5);
    pmuSetBits(0x90, 0x0F, 0x0F); // enable ALDO1..ALDO4
    delay(10);
    // ADC: 0x30 channel enable: bit0 batt V, bit2 VBUS V, bit3 VSYS V, bit4 die temp
    pmuSetBits(0x68, 0x01, 0x01); // BAT_DET_CTRL: battery detection enable
    pmuWrite8(0x30, 0x1D);
    delay(120);
  }
}
void pmuPoll() {
  if (!pmuOk) return;
  int s0 = pmuRead8(0x00), s1 = pmuRead8(0x01);
  pwr.batt = s0 >= 0 && (s0 & 0x08);                 // STATUS1 bit3 = battery connected
  bool vbusGood = s0 >= 0 && (s0 & 0x20);            // STATUS1 bit5 = VBUS good
  pwr.vbusIn = vbusGood && s1 >= 0 && !(s1 & 0x08);  // STATUS2 bit3 == 0
  pwr.vbat = pwr.batt ? pmuReadMv(0x34) / 1000.0f : 0.0f;   // 0x34/0x35 = battery voltage
  pwr.vbus = pwr.vbusIn ? pmuReadMv(0x38) / 1000.0f : 0.0f; // 0x38/0x39 = VBUS voltage
  pwr.vsys = pmuReadMv(0x3A) / 1000.0f;                     // 0x3A/0x3B = system voltage
  // 0x3C/0x3D = TS pin temperature (battery NTC): 22 + (7274 - raw)/20
  int th = pmuRead8(0x3C), tl = pmuRead8(0x3D);
  pwr.tempC = (th >= 0 && tl >= 0 && pwr.batt) ? (22.0f + (7274.0f - (float)(((th << 8) | tl) & 0x1FFF)) / 20.0f) : NAN;
  int pct = pmuRead8(0xA4);                                  // fuel-gauge percentage
  pwr.soc = (pwr.batt && pct >= 0 && pct <= 100) ? pct : -1;
}

bool i2cPresent(TwoWire &w, uint8_t a) { w.beginTransmission(a); return w.endTransmission() == 0; }

/* ---------------------------- SH1106 ------------------------------ */
void oledBegin() {
  if (i2cPresent(perBus, OLED_ADDR_1)) oledAddr = OLED_ADDR_1;
  else if (i2cPresent(perBus, OLED_ADDR_2)) oledAddr = OLED_ADDR_2;
  else { oledOk = false; return; }
  oledOk = display.begin(oledAddr, true);
  if (oledOk) { display.setContrast(0x80); display.setTextColor(SH110X_WHITE); display.clearDisplay(); display.display(); }
}

/* ---------------------------- BME280 ------------------------------ */
// Minimal Bosch BME280 driver (datasheet compensation; BMP280 fallback)
struct BmeCal {
  uint16_t T1; int16_t T2, T3;
  uint16_t P1; int16_t P2, P3, P4, P5, P6, P7, P8, P9;
  bool isBme, ok;
};
BmeCal bme;
int32_t bmeTfine;

bool bmeRead(uint8_t reg, uint8_t *buf, uint8_t n) {
  perBus.beginTransmission(bmeAddr); perBus.write(reg);
  if (perBus.endTransmission(false) != 0) return false;
  if (perBus.requestFrom(bmeAddr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = perBus.read();
  return true;
}
bool bmeWrite(uint8_t reg, uint8_t v) { perBus.beginTransmission(bmeAddr); perBus.write(reg); perBus.write(v); return perBus.endTransmission() == 0; }

void bmeBegin() {
  bmeOk = false; bme.ok = false;
  uint8_t cand[2] = { 0x76, 0x77 };
  for (uint8_t a : cand) {
    if (!i2cPresent(perBus, a)) continue;
    bmeAddr = a; uint8_t id = 0; bmeRead(0xD0, &id, 1);
    if (id == 0x60 || id == 0x58) { bme.isBme = (id == 0x60); break; }
  }
  if (!i2cPresent(perBus, bmeAddr)) return;
  uint8_t id = 0; if (!bmeRead(0xD0, &id, 1) || (id != 0x60 && id != 0x58)) return;
  uint8_t c[26]; if (!bmeRead(0x88, c, 26)) return;
  bme.T1 = c[0] | (c[1] << 8); bme.T2 = c[2] | (c[3] << 8); bme.T3 = c[4] | (c[5] << 8);
  bme.P1 = c[6] | (c[7] << 8); bme.P2 = c[8] | (c[9] << 8); bme.P3 = c[10] | (c[11] << 8);
  bme.P4 = c[12] | (c[13] << 8); bme.P5 = c[14] | (c[15] << 8); bme.P6 = c[16] | (c[17] << 8);
  bme.P7 = c[18] | (c[19] << 8); bme.P8 = c[20] | (c[21] << 8); bme.P9 = c[22] | (c[23] << 8);
  if (c[0] == 0xFF && c[1] == 0xFF) { bme.ok = false; return; }   // bogus calib
  bmeWrite(0xE0, 0xB6);       // soft reset
  delay(5);
  bmeWrite(0xF2, 0x00);       // hum off / ctrl_meas skipped
  bmeWrite(0xF4, 0x27);       // osrs_t x1, osrs_p x1, normal mode
  bmeWrite(0xF5, 0xA0);       // 1s standby
  bme.ok = true; bmeOk = true;
}
// --- BME280 ---
// Datasheet integer compensation (BMP280 datasheet section 8 / BME280 4.2.3).
// Returns T in 0.01 C units and sets bmeTfine. P is computed from 0xF7 (in hPa).
float bmeTempC01() {
  uint8_t d[3]; if (!bmeRead(0xFA, d, 3)) return NAN;
  int32_t adcT = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
  int32_t v1 = (((adcT >> 3) - ((int32_t)bme.T1 << 1))) * ((int32_t)bme.T2) >> 11;
  int32_t v2 = (((((adcT >> 4) - ((int32_t)bme.T1)) * ((adcT >> 4) - ((int32_t)bme.T1))) >> 12) * ((int32_t)bme.T3)) >> 14;
  bmeTfine = v1 + v2;
  return (bmeTfine * 5 + 128) >> 8;     // 0.01 C
}
float bmePressHpa() {
  uint8_t d[3]; if (!bmeRead(0xF7, d, 3)) return NAN;
  int32_t adcP = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
  int64_t var1 = (int64_t)bmeTfine - 128000;
  int64_t var2 = var1 * var1 * (int64_t)bme.P6;
  var2 = var2 + ((var1 * (int64_t)bme.P5) << 17);
  var2 = var2 + (((int64_t)bme.P4) << 35);
  var1 = ((var1 * var1 * (int64_t)bme.P3) >> 8) + ((var1 * (int64_t)bme.P2) << 12);
  var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)bme.P1) >> 33;
  if (var1 == 0) return NAN;
  int64_t p = 1048576 - adcP;
  p = (((p << 31) - var2) * 3125) / var1;
  var1 = ((int64_t)bme.P9 * (p >> 13) * (p >> 13)) >> 25;
  var2 = ((int64_t)bme.P8 * p) >> 19;
  p = ((p + var1 + var2) >> 8) + (((int64_t)bme.P7) << 4);
  return (float)p / 256.0f / 100.0f;   // Q24.8 Pa -> hPa
}

/* ---------------------------- QMI8658 ----------------------------- */
// QMI8658 IMU is wired to its own SPI bus on the T-Beam Supreme:
//   SCK 36, MISO 37, MOSI 35, CS 34 (INT 33).  Protocol: read = reg|0x80,
//   write = reg&0x7F, address auto-increment enabled via CTRL1 bit6.
SPIClass imuSpi(HSPI);
struct ImuCal { float offX = 0, offY = 0, offZ = 0; float ux = 0, uy = 0, uz = 1; bool upValid = false; } imu;
uint8_t imuWhoAmI = 0;
float attRollDeg = 0, attPitchDeg = 0, attYawDeg = 0;   // IMU attitude estimate (deg), see attitudeUpdate()
float attRollTrim = 0, attPitchTrim = 0;                // captured at first valid sample -> attitude relative to boot pose
uint32_t attLastMs = 0;
float liveAccelG = 0; bool liveAccelValid = false;      // live vertical accel (g, 1 g removed) at ~50 Hz, every state
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;      // dps, measured by the calibrate routine
static inline float wrapDeg(float a) { while (a > 180.0f) a -= 360.0f; while (a < -180.0f) a += 360.0f; return a; }

// Measures the resting "up" vector in body coordinates (average specific force
// at rest). Vertical acceleration is then the projection onto this vector, so
// the FSM works regardless of how the board is mounted. Call at boot (on the
// pad, upright) and from `imuzero`.
bool imuCalibrateUp() {
  if (!imuOk) return false;
  float sx = 0, sy = 0, sz = 0; int k = 0;
  for (int i = 0; i < 40; i++) {
    float x, y, z;
    if (imuReadAccelRaw(x, y, z)) { sx += x; sy += y; sz += z; k++; }
    delay(4);
  }
  if (k < 5) return false;
  float mx = sx / k - imu.offX, my = sy / k - imu.offY, mz = sz / k - imu.offZ;
  float n = sqrtf(mx * mx + my * my + mz * mz);
  if (n < 0.3f) return false;
  imu.ux = mx / n; imu.uy = my / n; imu.uz = mz / n; imu.upValid = true;
  attLastMs = 0;   // next attitudeUpdate() re-trims to this pose
  return true;
}

bool imuSpiWrite(uint8_t reg, uint8_t v) {
  imuSpi.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(IMU_SPI_CS, LOW);
  imuSpi.transfer(reg & 0x7F); imuSpi.transfer(v);
  digitalWrite(IMU_SPI_CS, HIGH);
  imuSpi.endTransaction();
  return true;
}
bool imuSpiRead(uint8_t reg, uint8_t *buf, size_t n) {
  imuSpi.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(IMU_SPI_CS, LOW);
  imuSpi.transfer(reg | 0x80);
  for (size_t i = 0; i < n; i++) buf[i] = imuSpi.transfer(0x00);
  digitalWrite(IMU_SPI_CS, HIGH);
  imuSpi.endTransaction();
  return true;
}
// QMI8658A errata found in LilyGO-LoRa-Series issue #327 (Dec 2026):
// Writing CTRL1 = 0x40 (ADDR_AI set while clearing bit 5) breaks the chip's
// register interface: WHO_AM_I then reads 0x3E instead of 0x05, writes stop
// sticking, and the state persists across ESP resets until the IMU is
// power-cycled. The fix is a read-modify-write that only sets ADDR_AI:
// CTRL1 becomes 0x60 = ADDR_AI | BE (big-endian output, the power-on default
// bit 5). Output samples must then be read big-endian (MSB first).
void imuPowerCycle() {
  // ALDO2 is the sensor rail on the T-Beam Supreme; toggling it power-cycles
  // the IMU without touching the radio/GPS rails.
  if (!pmuOk) return;
  pmuSetBits(0x90, 0x02, 0x00);   // ALDO2 off
  delay(150);
  pmuSetBits(0x90, 0x02, 0x02);   // ALDO2 on (3.3 V set in pmuBegin)
  delay(150);
}
void imuBegin() {
  imuOk = false; imuWhoAmI = 0;
  pinMode(IMU_SPI_CS, OUTPUT); digitalWrite(IMU_SPI_CS, HIGH);
  imuSpi.begin(IMU_SPI_SCK, IMU_SPI_MISO, IMU_SPI_MOSI, IMU_SPI_CS);
  imuSpiRead(0x00, &imuWhoAmI, 1);        // WHO_AM_I must be 0x05
  if (imuWhoAmI != 0x05) {
    // Known bad state (typically 0x3E) caused by old firmware writing CTRL1=0x40.
    Serial.printf("[IMU] WHO_AM_I=0x%02X (expected 0x05) - bad CTRL1 state, power-cycling sensor rail...\n", imuWhoAmI);
    imuPowerCycle();
    imuSpiRead(0x00, &imuWhoAmI, 1);
  }
  if (imuWhoAmI != 0x05) {
    Serial.printf("[IMU] still 0x%02X after power cycle - unplug/replug the board once; the fixed firmware will then keep the IMU healthy\n", imuWhoAmI);
    return;
  }
  uint8_t c1 = 0; imuSpiRead(0x02, &c1, 1);
  attLastMs = 0; attRollDeg = attPitchDeg = attYawDeg = 0; attRollTrim = attPitchTrim = 0; imu.upValid = false;
  liveAccelG = 0; liveAccelValid = false;
  imuSpiWrite(0x02, (uint8_t)(c1 | 0x40)); // CTRL1: set ADDR_AI only, keep BE (bit5) as-is -> 0x60
  imuSpiWrite(0x03, 0x23);                // CTRL2: accel +-8g (0x20) | ODR 1000 Hz (0x03)
  imuSpiWrite(0x04, 0x53);                // CTRL3: gyro +-512 dps (0x50) | ODR ~897 Hz
  imuSpiWrite(0x06, 0x00);                // CTRL5: LPF off
  imuSpiWrite(0x08, 0x03);                // CTRL7: accel enable (bit0) | gyro enable (bit1)
  delay(100);
  // final check: ID still correct, CTRL1 took, accelerometer returns non-zero
  uint8_t id2 = 0, c1r = 0; imuSpiRead(0x00, &id2, 1); imuSpiRead(0x02, &c1r, 1);
  float x, y, z; bool nz = imuReadAccelRaw(x, y, z) && (x != 0 || y != 0 || z != 0);
  imuOk = (id2 == 0x05) && nz;
  if (id2 != 0x05) imuWhoAmI = id2;
  if (imuOk) imuCalibrateUp();   // resting "up" vector for vertical-accel projection + attitude trim
  Serial.printf("[IMU] %s WHO_AM_I=0x%02X CTRL1=0x%02X accel z=%+.3fg%s up=(%+.2f,%+.2f,%+.2f)\n",
                imuOk ? "OK" : "FAIL", id2, c1r, z, nz ? "" : " (no data)", imu.ux, imu.uy, imu.uz);
}
float imuAccelScale() { return 8.0f / 32768.0f; }   // +-8g full scale
bool imuReadAccelRaw(float &x, float &y, float &z) {
  uint8_t b[6]; if (!imuSpiRead(0x35, b, 6)) return false;
  // Output registers are little-endian (LSB first) with CTRL1 = 0x60 on this
  // chip: a big-endian decode reads |g| ~ 10 g at rest, little-endian ~ 1 g.
  x = (int16_t)(b[0] | (b[1] << 8)) * imuAccelScale();
  y = (int16_t)(b[2] | (b[3] << 8)) * imuAccelScale();
  z = (int16_t)(b[4] | (b[5] << 8)) * imuAccelScale();
  return true;
}
float imuGyroScale() { return 512.0f / 32768.0f; }  // +-512 dps full scale (CTRL3=0x53)
bool imuReadGyroRaw(float &x, float &y, float &z) {
  uint8_t b[6]; if (!imuSpiRead(0x3B, b, 6)) return false;
  x = (int16_t)(b[0] | (b[1] << 8)) * imuGyroScale();
  y = (int16_t)(b[2] | (b[3] << 8)) * imuGyroScale();
  z = (int16_t)(b[4] | (b[5] << 8)) * imuGyroScale();
  return true;
}

/* Attitude estimate (complementary filter, runs at ~50 Hz even in IDLE).
   Body frame: X right, Y forward, Z = rocket longitudinal axis (accel Z reads
   ~+1 g at rest upright). Output angles are body-frame rotations that bring the
   measured "up" vector back to (0,0,1):
     rollDeg  : about body X  <- accel atan2(ay, az)      + gyro gx
     pitchDeg : about body Y  <- accel -atan2(ax, r)      + gyro gy
     yawDeg   : about body Z  <- integrated gyro gz (drifts slowly) */
void attitudeUpdate() {
  if (!imuOk) return;
  uint32_t now = millis();
  if (attLastMs == 0) {
    float x, y, z;
    if (imuReadAccelRaw(x, y, z)) {
      x -= imu.offX; y -= imu.offY; z -= imu.offZ;
      attRollDeg = attRollTrim = atan2f(y, z) * RAD_TO_DEG;
      attPitchDeg = attPitchTrim = -atan2f(x, sqrtf(y * y + z * z)) * RAD_TO_DEG;
      attYawDeg = 0;
      attLastMs = now;
    }
    return;
  }
  if (now - attLastMs < 15) return;
  float dt = (now - attLastMs) / 1000.0f;
  attLastMs = now;
  if (dt > 0.2f) dt = 0.2f;
  float ax, ay, az, gx, gy, gz;
  if (!imuReadAccelRaw(ax, ay, az)) return;
  imuReadGyroRaw(gx, gy, gz);
  ax -= imu.offX; ay -= imu.offY; az -= imu.offZ;
  // live vertical acceleration (used for telemetry even while IDLE on the pad)
  if (imu.upValid) { liveAccelG = (ax * imu.ux + ay * imu.uy + az * imu.uz) - 1.0f; liveAccelValid = true; }
  float rAcc = atan2f(ay, az) * RAD_TO_DEG;
  float pAcc = -atan2f(ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  attRollDeg  += (gx - gyroBiasX) * dt;
  attPitchDeg += (gy - gyroBiasY) * dt;
  attYawDeg   += (gz - gyroBiasZ) * dt;
  const float k = 0.04f;        // accelerometer correction per step (~0.5 s time constant)
  // wrap the correction error: accel angles jump between +180 and -180 when the
  // board is mounted upside-down, and a raw difference would spin the filter.
  attRollDeg  += wrapDeg(rAcc - attRollDeg) * k;
  attPitchDeg += wrapDeg(pAcc - attPitchDeg) * k;
  attYawDeg = wrapDeg(attYawDeg);
}

/* ---------------------- MPU6050 fallback (0x68) ------------------- */
bool mpuOk = false; uint8_t mpuAddr = 0x68;
bool mpuRead(uint8_t reg, uint8_t *buf, uint8_t n) {
  perBus.beginTransmission(mpuAddr); perBus.write(reg);
  if (perBus.endTransmission(false) != 0) return false;
  if (perBus.requestFrom(mpuAddr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = perBus.read();
  return true;
}
bool mpuWrite(uint8_t reg, uint8_t v) { perBus.beginTransmission(mpuAddr); perBus.write(reg); perBus.write(v); return perBus.endTransmission() == 0; }
void mpuBegin() {
  mpuOk = false;
  if (!i2cPresent(perBus, 0x68)) return;
  uint8_t id = 0; if (!mpuRead(0x75, &id, 1)) return;
  if (id != 0x68 && id != 0x70) return;
  mpuWrite(0x6B, 0x01); delay(10);
  mpuWrite(0x1B, 0x18);   // gyro +-2000 dps
  mpuWrite(0x1C, 0x00);   // accel +-2g
  mpuWrite(0x38, 0x01);   // INT enable data ready
  mpuOk = true;
}

/* ---------------------------- SX1262 ------------------------------ */
SX1262 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO1, PIN_LORA_RST, PIN_LORA_BUSY, SPI);
bool loraOk = false;
volatile bool loraRxFlag = false;
uint8_t loraRxBuf[256];
char lastRxText[256] = "";
float lastRxRssi = 0, lastRxSnr = 0;
uint32_t loraTx = 0, loraRxCount = 0, loraTxErrors = 0, loraLastTxMs = 0;
int16_t loraInitState = 0;
bool radioBusy = false;      // true while the radio is mid-TX/RX (never touch SPI then)

void setLoraRxFlag() { loraRxFlag = true; }

void loraBegin() {
  loraOk = false; radioBusy = false; loraRxFlag = false;
  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
  ConfigLoRa_t cfg;
  cfg.frequency = RADIOLIB_UNIT_MEGA(LORA_FREQ_MHZ);
  cfg.bandwidth = RADIOLIB_UNIT_KILO(LORA_BW_KHZ);
  cfg.spreadingFactor = LORA_SF;
  cfg.codingRate = LORA_CR;
  cfg.syncWord = LORA_SYNC;
  cfg.power = LORA_POWER_DBM;
  cfg.preambleLength = LORA_PREAMBLE;
  radio.setDio1Action(setLoraRxFlag);
  loraInitState = radio.begin(cfg);
  if (loraInitState == RADIOLIB_ERR_NONE) {
    loraOk = true;
    if (radio.startReceive() != RADIOLIB_ERR_NONE) loraOk = false;
  }
}

// Non-blocking-ish TX: the radio is put back into RX mode right after.
int loraSendText(const char *txt) {
  if (!loraOk) return RADIOLIB_ERR_CHIP_NOT_FOUND;
  loraRxFlag = false; radioBusy = true;
  int st = radio.transmit(txt);
  loraLastTxMs = millis();
  if (st == RADIOLIB_ERR_NONE) {
    loraTx++;
  } else { loraTxErrors++; }
  loraRxFlag = false;
  if (radio.startReceive() != RADIOLIB_ERR_NONE) loraOk = false;
  radioBusy = false;
  return st;
}

// Binary transmit (compact high-rate telemetry frame).
int loraSendBinary(const uint8_t *buf, size_t len) {
  if (!loraOk) return RADIOLIB_ERR_CHIP_NOT_FOUND;
  loraRxFlag = false; radioBusy = true;
  int st = radio.transmit((uint8_t *)buf, len);
  loraLastTxMs = millis();
  if (st == RADIOLIB_ERR_NONE) loraTx++; else loraTxErrors++;
  loraRxFlag = false;
  if (radio.startReceive() != RADIOLIB_ERR_NONE) loraOk = false;
  radioBusy = false;
  return st;
}

void loraPollRx() {
  if (!loraOk || radioBusy || !loraRxFlag) return;
  radioBusy = true; loraRxFlag = false;
  size_t len = radio.getPacketLength();
  if (len > sizeof(loraRxBuf)) len = sizeof(loraRxBuf);
  int st = radio.readData(loraRxBuf, len);
  if (st == RADIOLIB_ERR_NONE) {
    PadRadio::receive(loraRxBuf, len);
    lastRxRssi = radio.getRSSI(); lastRxSnr = radio.getSNR();
    size_t n = min(len, sizeof(lastRxText) - 1);
    memcpy(lastRxText, loraRxBuf, n); lastRxText[n] = 0;
    loraRxCount++;
    Serial.printf("[LORA RX] #%lu RSSI %.1f dBm SNR %.1f dB len %u: %s\n",
                  (unsigned long)loraRxCount, lastRxRssi, lastRxSnr, (unsigned)len, lastRxText);
  } else {
    Serial.printf("[LORA RX] readData error %d\n", st);
  }
  radio.clearIrqFlags(RADIOLIB_IRQ_RX_DEFAULT_FLAGS | RADIOLIB_IRQ_TX_DONE);
  loraRxFlag = false;
  if (radio.startReceive() != RADIOLIB_ERR_NONE) loraOk = false;
  radioBusy = false;
}

/* ------------------------ encoder (quadrature) ------------------------ */
// 4x decoding with change interrupts on both channels (10k pull-ups on the
// encoder outputs are recommended; outputs MUST be 3.3 V-safe).
volatile int32_t encCount = 0, encPrevCount = 0;
volatile uint8_t encPrev = 0;
volatile uint32_t encLastEdgeUs = 0;
volatile bool encOk = false;          // true once an edge has been seen
float encCpr = ENC_CPR_DEFAULT;        // counts per output-shaft revolution
float encRpm = 0; int8_t encDir = 0;
uint32_t encMeasMs = 0;
bool encInvert = false;

void IRAM_ATTR encIsr() {
  static const int8_t tbl[16] = { 0, 1, -1, 0,  -1, 0, 0, 1,  1, 0, 0, -1,  0, -1, 1, 0 };
  uint8_t cur = ((uint8_t)digitalRead(PIN_ENC_A) << 1) | (uint8_t)digitalRead(PIN_ENC_B);
  int8_t d = tbl[(encPrev << 2) | cur];
  encCount += encInvert ? -d : d;
  encPrev = cur; encLastEdgeUs = micros(); encOk = true;
}
void encBegin() {
  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP);
  encPrev = ((uint8_t)digitalRead(PIN_ENC_A) << 1) | (uint8_t)digitalRead(PIN_ENC_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encIsr, CHANGE);
  encMeasMs = millis();
}
void encUpdate(uint32_t now) {
  if (now - encMeasMs < 100) return;
  int32_t c = encCount;
  int32_t dc = c - encPrevCount; encPrevCount = c;
  float dt = (now - encMeasMs) / 1000.0f; encMeasMs = now;
  float rps = (dc / encCpr) / dt;
  encRpm = rps * 60.0f;
  encDir = (rps > 0.5f) ? 1 : (rps < -0.5f ? -1 : 0);
}
void encPrint() {
  Serial.printf("[ENC] count=%ld rpm=%.2f dir=%d cpr=%.1f ok=%d pins=A:%d,B:%d\n",
                (long)encCount, encRpm, encDir, encCpr, encOk ? 1 : 0, PIN_ENC_A, PIN_ENC_B);
}


/* ------------------------ motor (DRV8838) ------------------------ */
/* flow from the working motor test (EN=38, PH=39, SLP=21) + safety init */
void motorSafeInit() {
  // Called as the very first thing in setup(): nSLEEP has a pull-up on the
  // Pololu carrier, so drive SLP low, EN low, PH low before anything else.
  pinMode(PIN_MOTOR_SLP, OUTPUT); digitalWrite(PIN_MOTOR_SLP, LOW);
  pinMode(PIN_MOTOR_EN, OUTPUT);  digitalWrite(PIN_MOTOR_EN, LOW);
  pinMode(PIN_MOTOR_PH, OUTPUT);  digitalWrite(PIN_MOTOR_PH, LOW);
}
uint8_t motorPwm = MOTOR_SPEED_DEFAULT;
uint32_t motorTimeout = MOTOR_TIMEOUT_DEFAULT;
bool motorRunning = false, motorAuto = false;
uint32_t motorStart = 0;
float motorUsage = 0;     // mm of travel for auto recovery (simulated)

bool motorPwmReady = false;   // PWM currently applied to EN

void motorStop(const char *why) {
  // Hard stop: PWM to 0, then detach and hold EN, PH, nSLEEP as static LOW GPIOs.
  analogWrite(PIN_MOTOR_EN, 0);
  pinMode(PIN_MOTOR_EN, OUTPUT);  digitalWrite(PIN_MOTOR_EN, LOW);
  pinMode(PIN_MOTOR_PH, OUTPUT);  digitalWrite(PIN_MOTOR_PH, LOW);
  pinMode(PIN_MOTOR_SLP, OUTPUT); digitalWrite(PIN_MOTOR_SLP, LOW);
  motorPwmReady = false;
  if (motorRunning) Serial.printf("[MOTOR] stop%s%s%s\n", why ? " (" : "", why ? why : "", why ? ")" : "");
  motorRunning = false;
}
void motorRun(bool reverse, uint8_t pwm, uint32_t timeoutMs) {
  motorStop(nullptr);   // same init order as the proven `maw` test: analogWrite(EN,0) attaches PWM, pins parked LOW
  pinMode(PIN_MOTOR_SLP, OUTPUT); pinMode(PIN_MOTOR_PH, OUTPUT);
  digitalWrite(PIN_MOTOR_SLP, HIGH);
  // Direction: PH=HIGH gives positive encoder counts (forward).
  digitalWrite(PIN_MOTOR_PH, reverse ? LOW : HIGH);
  // Arduino analogWrite() on the verified EN pin (GPIO39). Manual ledcAttach()/
  // ledcWrite() on this pin only produced a brief twitch (~40 counts) while
  // analogWrite gives smooth speed control (1260 counts/800 ms at PWM 160).
  analogWrite(PIN_MOTOR_EN, pwm);
  motorPwmReady = true;
  // NOTE: never call digitalRead() on the EN pin here - on this core it switches
  // the pin back to the GPIO function and kills the PWM (that bug cost us the
  // first encoder runs: the motor only twitched ~25 counts at start-up).
  motorRunning = true; motorStart = millis(); motorTimeout = timeoutMs;
  Serial.printf("[MOTOR] %s pwm=%u timeout=%lu ms (pwmout=%s slp=%d ph=%d)\n", reverse ? "REVERSE" : "FORWARD", pwm, (unsigned long)timeoutMs,
                motorPwmReady ? "OK" : "FAILED", digitalRead(PIN_MOTOR_SLP), digitalRead(PIN_MOTOR_PH));
}

/* ------------------------ encoder pin finder ------------------------ */
// Sampled for transitions while the motor spins, so an encoder wired to
// unknown pins can be located automatically. Every GPIO that can be read
// safely at runtime is included (USB 19/20, flash 26-32 and the motor pins
// 21/38/39 are excluded). Buses are re-initialised after the scan.
static const uint8_t ENC_SCAN_PINS[] = {
  0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
  33, 34, 35, 36, 37, 40, 41, 42, 43, 44, 45, 46, 47, 48
};
#define ENC_SCAN_N ((uint8_t)(sizeof(ENC_SCAN_PINS) / sizeof(ENC_SCAN_PINS[0])))

void loraBegin();   // defined in the SX1262 section below
void encScanRestoreBuses() {
  // Undo pinMode changes made while probing shared/peripheral pins.
  perBus.end(); perBus.begin(PIN_OLED_SDA, PIN_OLED_SCL, 400000); perBus.setTimeOut(50);
  pmuBus.end(); pmuBus.begin(PIN_PMU_SDA, PIN_PMU_SCL, 400000); pmuBus.setTimeOut(50);
  GPS.end(); GPS.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  SPI.end(); SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
  loraBegin();                       // re-initialise the SX1262 and return it to RX
  encBegin();                        // re-attach encoder interrupts on PIN_ENC_A/B
}

void encScan(uint32_t ms, uint8_t pwm) {
  uint8_t pins[ENC_SCAN_N + 3];
  uint8_t n = ENC_SCAN_N;
  for (uint8_t i = 0; i < ENC_SCAN_N; i++) pins[i] = ENC_SCAN_PINS[i];
  // With pwm 0 (spin by hand) the motor pins are de-energised and can be probed too.
  if (pwm == 0) { motorStop("manual scan"); pins[n++] = PIN_MOTOR_SLP; pins[n++] = PIN_MOTOR_EN; pins[n++] = PIN_MOTOR_PH; }
  uint32_t edges[ENC_SCAN_N + 3], lows[ENC_SCAN_N + 3], samples = 0;
  uint8_t prev[ENC_SCAN_N + 3];
  for (uint8_t i = 0; i < n; i++) { pinMode(pins[i], INPUT_PULLUP); prev[i] = (uint8_t)digitalRead(pins[i]); edges[i] = 0; lows[i] = 0; }
  if (ms < 500) ms = 500; if (ms > 15000) ms = 15000;
  uint32_t runMs = ms - 500;                    // let the motor spin down for the last 500 ms
  if (pwm > 0 && runMs > 100) motorRun(false, pwm, runMs);   // auto-stops at runMs
  Serial.printf("[ENCSCAN] sampling %u GPIOs for %lu ms (motor pwm=%u%s)\n", n, (unsigned long)ms, pwm, pwm == 0 ? ", spin the shaft by hand" : "");
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    for (uint8_t i = 0; i < n; i++) {
      uint8_t cur = (uint8_t)digitalRead(pins[i]);
      if (cur != prev[i]) { edges[i]++; prev[i] = cur; }
      if (cur == LOW) lows[i]++;
    }
    samples++;
  }
  if (motorRunning) motorStop("scan done");
  Serial.printf("[ENCSCAN] %lu samples over %lu ms (~%.1f kHz sweep)\n", (unsigned long)samples, (unsigned long)(millis() - t0), samples * 1000.0f / (float)(millis() - t0));
  uint8_t found = 0;
  for (uint8_t i = 0; i < n; i++) {
    if (edges[i] > 0) {
      found++;
      Serial.printf("[ENCSCAN] ACTIVE GPIO%-2u edges=%lu rate=%.1fHz low=%.0f%%\n",
                    pins[i], (unsigned long)edges[i], edges[i] * 1000.0f / (float)ms, samples ? 100.0f * lows[i] / samples : 0.0f);
    }
  }
  if (!found) {
    Serial.println(F("[ENCSCAN] no toggling pin found on any GPIO - encoder not wired / not powered, or nothing moved"));
  } else {
    Serial.println(F("[ENCSCAN] GPIO6 at ~2 Hz is the GPS PPS output. Encoder channels = two pins with matching high edge counts."));
  }
  if (pwm == 0) motorSafeInit();
  encScanRestoreBuses();
}

/* Test the Arduino analogWrite() path on the (corrected) EN pin for comparison with ledcAttach. */
void motorAnalogTest(uint8_t pwm, uint32_t ms) {
  motorStop("maw"); motorPwmReady = false;
  pinMode(PIN_MOTOR_SLP, OUTPUT); pinMode(PIN_MOTOR_PH, OUTPUT);
  digitalWrite(PIN_MOTOR_SLP, HIGH); digitalWrite(PIN_MOTOR_PH, HIGH);
  analogWrite(PIN_MOTOR_EN, pwm);
  Serial.printf("[MAW] analogWrite(GPIO%d, %u) for %lu ms\n", PIN_MOTOR_EN, pwm, (unsigned long)ms);
  delay(ms);
  analogWrite(PIN_MOTOR_EN, 0); pinMode(PIN_MOTOR_EN, OUTPUT); digitalWrite(PIN_MOTOR_EN, LOW);
  motorStop("maw done");
}

/* Static 100% drive test (no LEDC): EN=HIGH, SLP=HIGH, PH=HIGH. */
void motorSpinFull(uint32_t ms) {
  motorStop("spin test"); motorPwmReady = false;
  pinMode(PIN_MOTOR_SLP, OUTPUT); pinMode(PIN_MOTOR_PH, OUTPUT); pinMode(PIN_MOTOR_EN, OUTPUT);
  digitalWrite(PIN_MOTOR_SLP, HIGH); digitalWrite(PIN_MOTOR_PH, HIGH); digitalWrite(PIN_MOTOR_EN, HIGH);
  Serial.printf("[MOTOR] static full drive for %lu ms (no PWM)\n", (unsigned long)ms);
  delay(ms);
  motorStop("spin test done");
}

/* Second-stage probe: GPIO39 is the only pin that switches the motor on
 * (EN). Keep it HIGH and test GPIO38/GPIO21 combinations as direction/sleep. */
void motorProbe2() {
  static const int8_t tbl[16] = { 0, 1, -1, 0,  -1, 0, 0, 1,  1, 0, 0, -1,  0, -1, 1, 0 };
  motorStop("probe2"); motorPwmReady = false;
  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(38, OUTPUT); pinMode(39, OUTPUT); pinMode(21, OUTPUT);
  Serial.println(F("[MPINS2] GPIO39 = EN. Testing GPIO38/GPIO21 as direction / sleep:"));
  for (uint8_t a = 0; a < 2; a++) for (uint8_t b = 0; b < 2; b++) {
    digitalWrite(39, LOW); digitalWrite(38, a ? HIGH : LOW); digitalWrite(21, b ? HIGH : LOW); delay(150);
    digitalWrite(39, HIGH);
    int32_t pc = 0; uint32_t edges = 0; uint8_t prev = encState2(); uint32_t t0 = millis();
    while (millis() - t0 < 500) { uint8_t c = encState2(); if (c != prev) { edges++; pc += tbl[(prev << 2) | c]; prev = c; } }
    digitalWrite(39, LOW);
    Serial.printf("[MPINS2] GPIO39=EN HIGH, GPIO38=%s, GPIO21=%s -> edges=%lu signed_q=%ld\n", a ? "HIGH" : "LOW ", b ? "HIGH" : "LOW ", (unsigned long)edges, (long)pc);
    delay(120);
  }
  // PWM on GPIO39 check: 20 kHz, duty 160
  pinMode(38, LOW); pinMode(21, HIGH);
  if (ledcAttach(39, 20000, 8)) { ledcWrite(39, 160); uint16_t hi = 0; for (uint16_t i = 0; i < 380; i++) { if (digitalRead(39)) hi++; delayMicroseconds(60); } ledcWrite(39, 0); ledcDetach(39); Serial.printf("[MPINS2] LEDC on GPIO39 duty=160 -> readback %u%%\n", (unsigned)(hi * 100 / 380)); }
  else Serial.println(F("[MPINS2] ledcAttach(39) failed"));
  digitalWrite(39, LOW); digitalWrite(38, LOW); digitalWrite(21, LOW);
  motorSafeInit(); motorPwmReady = false;
}

/* Polling-based encoder check (independent of the interrupt decoder):
 * spins the motor for (ms-250) at pwm and reports polled edges plus the
 * interrupt count delta, so a dead ISR can be told apart from a dead motor. */
/* Motor wiring probe: tries every assignment of the 3 driver pins
 * (38/39/21) to EN/PH/nSLEEP and both PH polarities at 100 % drive, using
 * encoder edges on PIN_ENC_A/B as the "it spun" detector. */
uint8_t encState2() { return ((uint8_t)digitalRead(PIN_ENC_A) << 1) | (uint8_t)digitalRead(PIN_ENC_B); }
void motorProbe() {
  motorStop("probe start"); motorPwmReady = false;
  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP);
  const uint8_t mp[3] = { PIN_MOTOR_EN, PIN_MOTOR_PH, PIN_MOTOR_SLP };
  static const uint8_t perms[6][3] = { {0,1,2}, {0,2,1}, {1,0,2}, {1,2,0}, {2,0,1}, {2,1,0} };
  int8_t found = -1; uint8_t foundPh = 0, hits = 0;
  Serial.println(F("[MPINS] probing ALL motor driver pin permutations (100% drive, 400 ms each)..."));
  for (uint8_t p = 0; p < 6; p++) {
    uint8_t en = mp[perms[p][0]], ph = mp[perms[p][1]], slp = mp[perms[p][2]];
    for (uint8_t pol = 0; pol < 2; pol++) {
      pinMode(en, OUTPUT); pinMode(ph, OUTPUT); pinMode(slp, OUTPUT);
      digitalWrite(en, LOW); digitalWrite(ph, LOW); digitalWrite(slp, LOW); delay(80);
      digitalWrite(slp, HIGH); digitalWrite(ph, pol ? HIGH : LOW); digitalWrite(en, HIGH);
      uint32_t edges = 0; uint8_t prev = encState2();
      uint32_t t0 = millis();
      while (millis() - t0 < 400) { uint8_t c = encState2(); if (c != prev) { edges++; prev = c; } }
      digitalWrite(en, LOW); digitalWrite(ph, LOW); digitalWrite(slp, LOW); delay(60);
      Serial.printf("[MPINS] EN=GPIO%-2u DIR=GPIO%-2u SLP=GPIO%-2u DIR=%s -> encoder edges=%lu%s\n", en, ph, slp, pol ? "HIGH" : "LOW ", (unsigned long)edges, edges > 4 ? "  <-- MOTOR SPUN" : "");
      if (edges > 4) { hits++; if (found < 0) { found = (int8_t)p; foundPh = pol; } }
    }
  }
  if (!hits) Serial.println(F("[MPINS] motor never turned in any pin permutation - check the external 5 V motor supply (VIN), DRV8838 VCC=3V3, common GND and OUT1/OUT2 wiring"));
  else Serial.println(F("[MPINS] use the permutation(s) marked MOTOR SPUN: EN pin = PWM, SLP pin = HIGH, DIR pin = HIGH/LOW for the two directions"));
  motorSafeInit(); motorPwmReady = false;
}

void encPollTest(uint32_t ms, uint8_t pwm) {
  static const int8_t tbl[16] = { 0, 1, -1, 0,  -1, 0, 0, 1,  1, 0, 0, -1,  0, -1, 1, 0 };
  if (ms < 300) ms = 300; if (ms > 10000) ms = 10000;
  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP);
  encBegin();
  int32_t base = encCount; uint32_t eA = 0, eB = 0; int32_t pc = 0;
  uint8_t prev = ((uint8_t)digitalRead(PIN_ENC_A) << 1) | (uint8_t)digitalRead(PIN_ENC_B);
  if (pwm > 0) motorRun(false, pwm, ms - 250);
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    uint8_t cur = ((uint8_t)digitalRead(PIN_ENC_A) << 1) | (uint8_t)digitalRead(PIN_ENC_B);
    if (cur != prev) {
      if (((cur >> 1) & 1) != ((prev >> 1) & 1)) eA++;
      if ((cur & 1) != (prev & 1)) eB++;
      pc += tbl[(prev << 2) | cur]; prev = cur;
    }
  }
  if (motorRunning) motorStop("encpoll done");
  Serial.printf("[ENCPOLL] polled_edgesA=%lu polled_edgesB=%lu polled_quad=%ld | isr_count_delta=%ld isr_ok=%d pins A=%d B=%d pwm=%u\n",
                (unsigned long)eA, (unsigned long)eB, (long)pc, (long)(encCount - base), encOk ? 1 : 0, PIN_ENC_A, PIN_ENC_B, pwm);
}

/* ---------------------- sensor layer (real / simulated / bypass) ---------------------- */
float padPressureHpa = REF_PRESSURE_HPA;   // pressure at altitude 0
float baselineNoiseG = 0;                    // optional low-pass baseline of accel (IDLE)
float accelLP = 0; bool accelLPInit = false;
bool bypassOn = false;                       // if real buses are absent, simulate
float fakeAltM = 0, fakeAccelG = 0;

// Live environment + GPS values broadcast in the LoRa telemetry extension
// (all read continuously, even while IDLE on the pad).
float envTempC = NAN, envPressHpa = NAN, envBaroAltM = NAN;   // BME280
uint32_t envLastMs = 0;
uint8_t gpsFix = 0, gpsSats = 0, gpsView = 0;                 // NMEA GGA / GSV
float gpsLat = 0, gpsLon = 0, gpsAltM = 0;

float baroAlt(float p) { return 44330.0f * (1.0f - powf(p / padPressureHpa, 0.190295f)); } // ISA, 0..~11 km

// Housekeeping poll (~2 Hz): BME280 temperature + pressure -> relative altitude.
// Runs in every state so the ground station/dashboard always shows live values.
void envPoll() {
  uint32_t now = millis();
  if (now - envLastMs < 500) return;
  envLastMs = now;
  if (!(bmeOk && bme.ok)) return;
  float tc = bmeTempC01();          // must run first: sets bmeTfine for pressure
  float p = bmePressHpa();
  if (!isnan(tc)) envTempC = tc / 100.0f;
  if (!isnan(p) && p > 100.0f && p < 1200.0f) {
    envPressHpa = p;
    envBaroAltM = baroAlt(p);
  }
}

// Guided calibration (run while the rocket sits still on the pad, upright):
//  - averages ~150 accel + gyro samples (~0.5 s): gyro bias, |g| sanity check,
//    resting "up" vector (vertical axis for accel projection)
//  - re-zeros the barometric altitude at the current pressure -> distance from pad
//  - re-trims roll/pitch/yaw so the current pose reads 0,0,0
bool calibrateAll() {
  bool imuDone = false, baroDone = false;
  Serial.println(F("[CAL] start: keep the board still (pad pose = 0,0,0)"));
  if (imuOk) {
    float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0; int k = 0;
    for (int i = 0; i < 150; i++) {
      float x, y, z, p, q, r;
      if (imuReadAccelRaw(x, y, z) && imuReadGyroRaw(p, q, r)) { ax += x; ay += y; az += z; gx += p; gy += q; gz += r; k++; }
      delay(3);
    }
    if (k > 10) {
      ax /= k; ay /= k; az /= k; gx /= k; gy /= k; gz /= k;
      imuDone = true;
      gyroBiasX = gx; gyroBiasY = gy; gyroBiasZ = gz;
      imu.offX = imu.offY = imu.offZ = 0.0f;
      float n = sqrtf(ax * ax + ay * ay + az * az);
      if (n > 0.3f) { imu.ux = ax / n; imu.uy = ay / n; imu.uz = az / n; imu.upValid = true; }
      liveAccelG = 0; liveAccelValid = imu.upValid;
      Serial.printf("[CAL] IMU: |g|=%.3f g (expect ~1.000), accel avg (%.3f %.3f %.3f) g, gyro bias (%.2f %.2f %.2f) dps, up=(%+.3f %+.3f %+.3f)\n",
                    n, ax, ay, az, gx, gy, gz, imu.ux, imu.uy, imu.uz);
    } else Serial.println(F("[CAL] IMU: no data"));
  } else Serial.println(F("[CAL] IMU: not available"));
  if (imu.upValid) {  // up vector / trims measured once more on the clean sample
    imuDone = imuCalibrateUp() && imuDone;
  } else imuDone = false;
  attLastMs = 0; attRollDeg = attPitchDeg = attYawDeg = 0; attRollTrim = attPitchTrim = 0;
  if (bmeOk && bme.ok) {
    float s = 0; int kb = 0;
    for (int i = 0; i < 20; i++) { bmeTempC01(); float p = bmePressHpa(); if (!isnan(p) && p > 100.0f && p < 1200.0f) { s += p; kb++; } delay(5); }
    if (kb) {
      baroDone = true;
      padPressureHpa = s / kb;
      envLastMs = 0; envPoll();
      Serial.printf("[CAL] BARO: pad pressure %.2f hPa -> distance from pad = 0.0 m\n", padPressureHpa);
    } else Serial.println(F("[CAL] BARO: no valid pressure samples"));
  } else Serial.println(F("[CAL] BARO: not available"));
  Serial.println(imuDone && baroDone ? F("[CAL] done: calibration applied") : F("[CAL] failed: incomplete"));
  return imuDone && baroDone;
}

bool readAccel(float &gUp) {
  if (imuOk) {
    float x, y, z; if (!imuReadAccelRaw(x, y, z)) return false;
    x -= imu.offX; y -= imu.offY; z -= imu.offZ;
    // Vertical axis = calibrated resting "up" vector in body coordinates (falls
    // back to +Z when no calibration is available). A stationary board reads
    // 1 g along it, so subtract that to get vertical acceleration in g.
    if (imu.upValid) gUp = (x * imu.ux + y * imu.uy + z * imu.uz) - 1.0f;
    else gUp = z - 1.0f;
    return true;
  }
  if (mpuOk) {
    uint8_t b[6]; if (!mpuRead(0x3B, b, 6)) return false;
    gUp = (int16_t)(b[4] | (b[5] << 8)) / 16384.0f - imu.offZ - 1.0f;
    return true;
  }
  return false;
}
bool readBaro(float &alt) {
  if (bmeOk && bme.ok) {
    float p = bmePressHpa(); if (isnan(p) || p < 100 || p > 1200) return false;
    alt = baroAlt(p);
    return true;
  }
  return false;
}

/* build a sensor sample from the real IMU + barometer; returns false if neither responds */
bool readSensors(SensorSample &s) {
  float g = NAN, alt = NAN;
  bool ha = readAccel(g), hb = readBaro(alt);
  if (!ha && !hb) { s.valid = false; return false; }
  if (!ha) g = 0;               // no IMU: accel stays 0 (never fires burn)
  if (!hb) alt = 0;             // no barometer: altitude stays 0
  s.accelGup = g; s.altM = alt; s.valid = true;
  return true;
}

/* ---------------------------- display ----------------------------- */
uint16_t displayMs = 0; uint8_t displayIdx = 0;
void dispPrintf(int x, int y, const char *fmt, ...) {
  char b[48]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  if (x >= 0) display.setCursor(x, y);   // -1,-1 keeps the cursor where drawScreen put it
  display.print(b);
}
void drawScreen() {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  dispPrintf(-1, -1, "FC %s%s", STATE_NAME[flight.state], sim.active ? " SIM" : "");
  display.drawFastHLine(0, 10, 128, SH110X_WHITE);
  display.setCursor(0, 13);
  dispPrintf(-1, -1, "A %+5.2fg  H %7.1fm", flight.accelGup, flight.altM);
  display.setCursor(0, 23);
  dispPrintf(-1, -1, "Peak %7.1fm  n=%u", flight.peakAlt, flight.count);
  display.setCursor(0, 33);
  if (pmuOk) dispPrintf(-1, -1, "BAT %.2fV %3d%% %s", pwr.vbat, pwr.soc < 0 ? 0 : pwr.soc, pwr.vbusIn ? "USB" : "   ");
  else dispPrintf(-1, -1, "BAT -- PMU missing");
  display.setCursor(0, 43);
  dispPrintf(-1, -1, "LoRa %s ok=%lu e=%lu", loraOk ? (radioBusy ? "tx" : "rx") : "NO", (unsigned long)loraTx, (unsigned long)loraTxErrors);
  display.setCursor(0, 53);
  dispPrintf(-1, -1, "I%s B%s M%s  %s", imuOk || mpuOk ? "Y" : "-", bmeOk ? "Y" : "-", motorRunning ? "ON" : "--",
                 flight.state == ST_LANDED ? "LANDED" : (sim.active ? "sim" : ""));
  display.display();
}

/* ---------------------------- telemetry --------------------------- */
/* Distance from the pad zero point (m). On the pad / after landing the FSM is
   not fed, so report the live barometer height relative to the zero point set
   by `zero`, `calibrate` or `altitude 0`. In live flight states / sim report
   the FSM's altitude (the same barometric source, sampled at 50 Hz). */
float padDistM() {
  if (sim.active) return flight.altM;
  bool liveState = (flight.state == ST_ARMED || flight.state == ST_BURN || flight.state == ST_COAST || flight.state == ST_DESCENT);
  if (liveState) return flight.altM;
  return !isnan(envBaroAltM) ? envBaroAltM : flight.altM;
}
float padPeakM() { return fmaxf(flight.peakAlt, fmaxf(0.0f, padDistM())); }

bool telemOn = true; uint32_t telemRate = TELEM_RATE_MS, telemLast = 0;
void sendTelemetry(bool force = false) {
  uint32_t now = millis();
  if (!force && (!telemOn || now - telemLast < telemRate)) return;
  if (sim.active && now - telemLast < 100) return; // never flood
  telemLast = now;
  // LoRa payload: 10 core fields (backward compatible) followed by the live
  // sensor extension (BME280, GPS, PMU, sensor health, encoder). Parsed by the
  // XIAO ground station's src/packet.rs decode_ascii_fc().
  char buf[256];
  float bAlt = isnan(envBaroAltM) ? 0.0f : envBaroAltM;
  float tC   = isnan(envTempC)    ? 0.0f : envTempC;
  float pH   = isnan(envPressHpa) ? 0.0f : envPressHpa;
  // In IDLE/LANDED the FSM does not feed samples, so flight.accelGup stays 0.
  // Report the live IMU vertical acceleration instead whenever it is available
  // (sim mode keeps its synthetic value).
  float accelOut = (liveAccelValid && !sim.active) ? liveAccelG : flight.accelGup;
  float altOut = padDistM(), peakOut = padPeakM();
  snprintf(buf, sizeof(buf),
           "FC,%s,%s,%.2f,%.1f,%.1f,%.2f,%.2f,%d,%lu,"
           "%.1f,%.2f,%.2f,%u,%u,%u,%.7f,%.7f,%.1f,%.2f,%u,%u,%u,%u,%ld,%u,"
           "%.1f,%.1f,%.1f,fc-2," DARC_BUILD_ID,
           STATE_NAME[flight.state], (sim.active || bypassOn) ? "SIM" : "LIVE",
           accelOut, altOut, peakOut,
           pmuOk ? pwr.vbat : 0.0f, pmuOk ? pwr.vbus : 0.0f,
           pmuOk ? pwr.soc : -1, (unsigned long)(now / 1000),
           bAlt, tC, pH,
           (unsigned)gpsFix, (unsigned)gpsSats, (unsigned)gpsView,
           (double)gpsLat, (double)gpsLon, (double)gpsAltM,
           pmuOk ? pwr.vsys : 0.0f,
           (imuOk || mpuOk) ? 1u : 0u, bmeOk ? 1u : 0u, pmuOk ? 1u : 0u, loraOk ? 1u : 0u,
           (long)encCount, motorRunning ? 1u : 0u,
           (double)wrapDeg(attRollDeg - attRollTrim), (double)wrapDeg(attPitchDeg - attPitchTrim), (double)attYawDeg);
  // USB line for the PC ground station (starts with '$FC,'). Field order:
  // 1 state, 2 src, 3 accel_g, 4 alt_m, 5 peak_m, 6 vbat, 7 vbus, 8 vsys, 9 soc,
  // 10 uptime_ms, 11 imuOk, 12 bmeOk, 13 loraOk, 14 tx, 15 txerr, 16 rx,
  // 17 rssi, 18 snr, 19 state_ms, 20 debounce, 21 enc_count, 22 enc_rpm, 23 motorOn
  Serial.printf("$FC,%s,%s,%.2f,%.1f,%.1f,%.2f,%.2f,%.2f,%d,%lu,%d,%d,%d,%lu,%lu,%lu,%.1f,%.1f,%u,%u,%ld,%.2f,%d\n",
                STATE_NAME[flight.state], (sim.active || bypassOn) ? "SIM" : "LIVE",
                accelOut, altOut, peakOut,
                pmuOk ? pwr.vbat : 0.0f, pmuOk ? pwr.vbus : 0.0f, pmuOk ? pwr.vsys : 0.0f,
                pmuOk ? pwr.soc : -1, (unsigned long)now,
                imuOk || mpuOk, bmeOk, loraOk,
                (unsigned long)loraTx, (unsigned long)loraTxErrors, (unsigned long)loraRxCount,
                lastRxRssi, lastRxSnr, (unsigned)(now - flight.stateSince), (unsigned)thr.debounce,
                (long)encCount, encRpm, motorRunning ? 1 : 0);
  if (loraOk && !radioBusy) {
    int st = loraSendText(buf);
    if (st != RADIOLIB_ERR_NONE) Serial.printf("[LORA TX] error %d\n", st);
  }
}

/* ------------------- high-rate compact binary telemetry ------------------- */
// Fast v2: FA 58, state, uptime_ms, alt_dm, peak_dm, accel_mg,
// signed XYZ angles in tenths of a degree, flags, sequence (LE, 22 bytes).
bool fastOn = true;
bool gpsLog = false;                 // `gpslog on|off`: echo raw NMEA to USB serial
uint32_t fastRateMs = 20, fastNextMs = 0, fastCount = 0;
void sendFastTelemetry() {
  if (!fastOn || !loraOk || radioBusy) return;
  uint32_t now = millis();
  // Absolute 20 ms schedule (50 Hz, no cumulative drift); if the loop stalled
  // (e.g. OLED refresh) resync instead of bursting to catch up.
  if ((int32_t)(now - fastNextMs) < 0) return;
  if (fastNextMs == 0 || (int32_t)(now - fastNextMs) > (int32_t)(fastRateMs * 2)) fastNextMs = now;
  fastNextMs += fastRateMs;
  uint8_t f[FAST_SIZE];
  float altFromPad = padDistM();   // baro distance from the zero point
  int16_t alt_dm = (int16_t)constrain((long)lroundf(altFromPad * 10.0f), -32768L, 32767L);
  float peakM = padPeakM();
  int16_t pk_dm  = (int16_t)constrain((long)lroundf(peakM * 10.0f), -32768L, 32767L);
  float accOut = (liveAccelValid && !sim.active) ? liveAccelG : flight.accelGup;
  int16_t acc_mg = (int16_t)constrain((long)lroundf(accOut * 1000.0f), -32768L, 32767L);
  const float angles[] = {attRollDeg - attRollTrim, attPitchDeg - attPitchTrim, attYawDeg};
  auto tenths = [](float angle) { return (int16_t)lroundf(wrapDeg(angle)*10.0f); };
  uint8_t flags = ((imuOk || mpuOk) ? 1 : 0) | ((gpsFix & 3) << 1) | (loraOk ? 16 : 0)
        | (flight.state == ST_IDLE ? 32 : 0) | ((sim.active || bypassOn) ? 64 : 0);
  packFast(f, flight.state, now, alt_dm, pk_dm, acc_mg, tenths(angles[0]),
           tenths(angles[1]), tenths(angles[2]), flags, fastCount);
  if (loraSendBinary(f, sizeof(f)) == RADIOLIB_ERR_NONE) fastCount++;
}

/* ---------------------------- commands ---------------------------- */
char lineBuf[128]; uint8_t lineLen = 0;

void printHelp() {
  Serial.println(F("cmds: help status scan onboard sim [pad burn apogee] arm reset"));
  Serial.println(F("      inject <state> [n]  sensors  altitude <m>  calibrate|imuzero  bypass on|off"));
  Serial.println(F("      fast on|off|rate <ms>  (compact binary telemetry, default 50 Hz @ 20 ms)"));
  Serial.println(F("      thr <name> <v>  lora  tx <text>  tele on|off|rate <ms>  rx"));
  Serial.println(F("      m fwd|rev|stop [ms]  m auto on|off  m pwm <n>  enc [reset|cpr n|inv on|off]"));
  Serial.println(F("      encscan [ms] [pwm]   probe free GPIOs for encoder pulses while spinning the motor (pwm 0 = spin by hand)"));
  Serial.println(F("      imureg <reg>  imuw <reg> <val>  setfake <g> <alt>"));
}
void printStatus() {
  pmuPoll();
  Serial.println(F("--- STATUS ---"));
  Serial.printf("STATE %s%s  accel %.2fg  alt %.1fm  peak %.1fm  cnt %u  t_in_state %lu ms\n",
                STATE_NAME[flight.state], sim.active ? " (SIM)" : " (LIVE)", flight.accelGup, flight.altM,
                flight.peakAlt, flight.count, (unsigned long)(millis() - flight.stateSince));
  char tbuf[16];
  if (isnan(pwr.tempC)) strcpy(tbuf, "n/a"); else snprintf(tbuf, sizeof(tbuf), "%.1fC", pwr.tempC);
  Serial.printf("PMU %s id=0x%02X VBAT %.3fV%s VBUS %.3fV%s VSYS %.3fV SOC %s%d%% batt=%d vbus=%d T %s\n",
                pmuOk ? "OK" : "MISSING", pmuRead8(0x03),
                pwr.vbat, pwr.batt ? "" : "(no batt)", pwr.vbus, pwr.vbusIn ? "" : "(no vbus)", pwr.vsys,
                pwr.soc < 0 ? "--/" : "/", pwr.soc, pwr.batt, pwr.vbusIn, tbuf);
  Serial.printf("OLED %s @0x%02X  BME %s @0x%02X  IMU(QMI8658 SPI cs%d) %s whoami=0x%02X  MPU %s\n",
                oledOk ? "OK" : "MISSING", oledAddr, bmeOk ? "OK" : "MISSING", bmeAddr,
                IMU_SPI_CS, imuOk ? "OK" : "MISSING", imuWhoAmI, mpuOk ? "OK" : "no");
  Serial.printf("LORA %s  init=%d  tx=%lu  txerr=%lu  rx=%lu  rssi_last=%.1f snr=%.1f\n",
                loraOk ? "OK" : "MISSING", loraInitState, (unsigned long)loraTx, (unsigned long)loraTxErrors,
                (unsigned long)loraRxCount, lastRxRssi, lastRxSnr);
  Serial.printf("MOTOR %s pwm=%u auto=%d  EN=%d PH=%d SLP=%d\n", motorRunning ? "RUN" : "STOP", motorPwm, motorAuto, PIN_MOTOR_EN, PIN_MOTOR_PH, PIN_MOTOR_SLP);
  Serial.printf("ENC count=%ld rpm=%.2f dir=%d cpr=%.1f ok=%d pins=A:%d,B:%d\n", (long)encCount, encRpm, encDir, encCpr, encOk ? 1 : 0, PIN_ENC_A, PIN_ENC_B);
  Serial.printf("THR burn>%.2fg coast<%.2fg apogee_drop>%.1fm land|a|<%.2fg land_alt<%.1fm debounce=%u\n",
                thr.burnG, thr.coastG, thr.apogeeDrop, thr.landG, thr.landAlt, thr.debounce);
  Serial.printf("FSM transitions=%lu  padPressure=%.2f hPa  bypass=%d\n", (unsigned long)flight.transitions, padPressureHpa, bypassOn);
}
void printI2cScan() {
  Serial.println(F("I2C scan (peripheral bus 17/18):"));
  for (uint8_t a = 1; a < 127; a++) if (i2cPresent(perBus, a)) {
    const char *n = a == OLED_ADDR_1 || a == OLED_ADDR_2 ? "OLED" : a == 0x1C ? "QMC6310 MAG" :
                    a == 0x7C ? "QMC6309 MAG" : a == 0x76 || a == 0x77 ? "BME/BMP" : a == 0x68 ? "MPU/DS3231" : "device";
    Serial.printf("  0x%02X %s\n", a, n);
  }
  Serial.println(F("I2C scan (PMU bus 42/41):"));
  for (uint8_t a = 1; a < 127; a++) if (i2cPresent(pmuBus, a))
    Serial.printf("  0x%02X %s\n", a, a == AXP_ADDR ? "AXP2101" : a == 0x51 ? "PCF8563 RTC" : "device");
  Serial.printf("IMU QMI8658 (SPI cs%d): %s WHO_AM_I=0x%02X\n", IMU_SPI_CS, imuOk ? "OK" : "MISSING", imuWhoAmI);
  Serial.printf("LoRa init state=%d (0=OK, -2=timeout, -7=-701 chip not found, ...)\n", loraInitState);
}

void dumpOnboard() {
  if (!pmuOk) { Serial.println(F("PMU missing")); return; }
  Serial.println(F("AXP2101 registers 0x00..0x43 and 0x90..0x95:"));
  for (uint8_t r = 0; r < 0x44; r += 8) {
    Serial.printf("  %02X:", r);
    for (uint8_t i = 0; i < 8 && r + i < 0x44; i++) { int v = pmuRead8(r + i); if (v < 0) Serial.print(F(" --")); else Serial.printf(" %02X", v); }
    Serial.println();
  }
  Serial.printf("  90: %02X(ALDO/DCDC on) 92: %02X 93: %02X 94: %02X 95: %02X  A4: %02X(batt%%)\n",
                pmuRead8(0x90), pmuRead8(0x92), pmuRead8(0x93), pmuRead8(0x94), pmuRead8(0x95), pmuRead8(0xA4));
  Serial.printf("raw 34/35 vbat=%d mV  38/39 vbus=%d mV  3A/3B vsys=%d mV  3C/3D ts=%d  3E/3F=%d  40/41=%d\n",
                (int)pmuReadMv(0x34), (int)pmuReadMv(0x38), (int)pmuReadMv(0x3A), (int)pmuReadMv(0x3C), (int)pmuReadMv(0x3E), (int)pmuReadMv(0x40));
  Serial.println(F("Compare these with a multimeter before trusting SOC. No battery => vbat reads ~0."));
}

void printSensors() {   // one interactive read of the real devices + sim values
  float g = 0, alt = 0;
  bool ha = readAccel(g), hb = readBaro(alt);
  Serial.printf("IMU %s accelZ %.3f g (bias x%.3f y%.3f z%.3f)\n", ha ? "OK" : "no data", g, imu.offX, imu.offY, imu.offZ);
  if (ha) { float x, y, z; if (imuOk && imuReadAccelRaw(x, y, z)) Serial.printf("IMU raw: x %.3f y %.3f z %.3f g\n", x - imu.offX, y - imu.offY, z - imu.offZ); }
  if (bmeOk) {
    float t = bmeTempC01(), p = bmePressHpa();
    Serial.printf("BARO OK P %.2f hPa T %.2f C alt %.2f m (pad %.2f hPa)\n", p, t / 100.0f, hb ? alt : NAN, padPressureHpa);
  } else Serial.println(F("BARO no data (BME/BMP not found)"));
  Serial.printf("FSM source: sim=%d bypass=%d  now accel %.2fg alt %.1fm\n", sim.active, bypassOn, flight.accelGup, flight.altM);
}

void processLine(char *s) {
  char cmd[24] = {0}; int argc = 0; char *argv[6] = {0};
  char *t = strtok(s, " \t,"); if (!t) return;
  strncpy(cmd, t, sizeof(cmd) - 1);
  while ((t = strtok(NULL, " \t,")) && argc < 6) argv[argc++] = t;

  if (!strcasecmp(cmd, "log") && flight.state == ST_IDLE && !motorRunning && !motorAuto) {
    Recorder::inspect(argc ? argv[0] : "");
  }
  else if (!strcasecmp(cmd, "help")) printHelp();
  else if (!strcasecmp(cmd, "status")) printStatus();
  else if (!strcasecmp(cmd, "scan")) printI2cScan();
  else if (!strcasecmp(cmd, "onboard")) dumpOnboard();
  else if (!strcasecmp(cmd, "sensors")) printSensors();
  else if (!strcasecmp(cmd, "sim")) {
    float p = argc > 0 ? atof(argv[0]) : 1.0f, b = argc > 1 ? atof(argv[1]) : 1.0f, h = argc > 2 ? atof(argv[2]) : 150.0f;
    simStart(p, b, h);
  }
  else if (!strcasecmp(cmd, "arm")) {
    if (sim.active) { Serial.println(F("sim running - use 'sim' or 'reset'")); }
    else if (flight.state == ST_IDLE) { flight.set(ST_ARMED); Serial.println(F("ARMED (live sensors)")); }
    else if (flight.state == ST_ARMED) { flight.set(ST_IDLE); Serial.println(F("DISARMED")); }
  }
  else if (!strcasecmp(cmd, "reset")) { sim.active = false; flight.reset(); Serial.println(F("state -> IDLE")); }
  else if (!strcasecmp(cmd, "inject")) {
    if (argc < 1) { Serial.println(F("inject <idle|armed|burn|coast|descent|landed|freefall> [n]")); return; }
    int n = argc > 1 ? atoi(argv[1]) : (int)thr.debounce + 2;
    sim.active = false;
    // 'armed' and 'idle' also move the FSM there (IDLE would otherwise hold forever)
    if (!strcasecmp(argv[0], "armed")) flight.set(ST_ARMED);
    else if (!strcasecmp(argv[0], "idle")) flight.set(ST_IDLE);
    for (int i = 0; i < n; i++) {
      SensorSample s = {0, 0, true};
      if (!strcasecmp(argv[0], "burn")) { s.accelGup = 3.0f; s.altM = flight.altM + 0.5f; }
      else if (!strcasecmp(argv[0], "coast")) { s.accelGup = 0.0f; s.altM = flight.altM + 1.0f; }
      else if (!strcasecmp(argv[0], "freefall")) { s.accelGup = -1.0f; s.altM = flight.altM; }
      else if (!strcasecmp(argv[0], "descent")) { s.accelGup = -1.0f; s.altM = flight.peakAlt - 5.0f; }
      else if (!strcasecmp(argv[0], "landed")) { s.accelGup = 0.0f; s.altM = 0.5f; }
      else if (!strcasecmp(argv[0], "armed")) { s.accelGup = 0.0f; s.altM = 0.0f; }
      flight.update(s);
    }
    Serial.printf("[INJECT] %s x%d -> %s (peak %.1f)\n", argv[0], n, STATE_NAME[flight.state], flight.peakAlt);
  }
  else if (!strcasecmp(cmd, "altitude")) {
    if (argc < 1) { Serial.printf("pad pressure %.2f hPa\n", padPressureHpa); return; }
    // make current real pressure equal <m>: pad = p_now / (1 - m/44330)^(1/0.190295)
    float nowP = bme.ok ? bmePressHpa() : NAN;
    float m = atof(argv[0]);
    if (isnan(nowP)) { padPressureHpa = 1013.25f * powf(1.0f - m / 44330.0f, -5.25588f); }
    else padPressureHpa = nowP / powf(1.0f - m / 44330.0f, 1.0f / 0.190295f);
    Serial.printf("pad pressure set to %.3f hPa (so altitude reads %.1f m)\n", padPressureHpa, m);
  }
  else if (!strcasecmp(cmd, "imuzero")) {
    // Full IMU calibration: gyro bias, resting up-vector, attitude trim (+ baro pad zero).
    calibrateAll();
  }
  else if (!strcasecmp(cmd, "bypass")) {
    bypassOn = argc && !strcasecmp(argv[0], "on");
    Serial.printf("bypass %s: live ARMED..DESCENT states use the synthetic sample %.2fg / %.1fm instead of the real sensors (change with 'setfake <g> <alt_m>'); IDLE and LANDED are never fed.\n", bypassOn ? "ON" : "OFF", fakeAccelG, fakeAltM);
  }
  else if (!strcasecmp(cmd, "setfake")) {
    if (argc >= 2) { fakeAccelG = atof(argv[0]); fakeAltM = atof(argv[1]); }
    Serial.printf("fake sample %.2fg / %.1fm (used only when bypass ON and a sensor is missing)\n", fakeAccelG, fakeAltM);
  }
  else if (!strcasecmp(cmd, "thr")) {
    if (argc < 2) { printStatus(); return; }
    float v = atof(argv[1]);
    if (!strcasecmp(argv[0], "burn")) thr.burnG = v;
    else if (!strcasecmp(argv[0], "coast")) thr.coastG = v;
    else if (!strcasecmp(argv[0], "apogee")) thr.apogeeDrop = v;
    else if (!strcasecmp(argv[0], "land_a")) thr.landG = v;
    else if (!strcasecmp(argv[0], "land_alt")) thr.landAlt = v;
    else if (!strcasecmp(argv[0], "deb")) thr.debounce = (uint8_t)max(1.0f, v);
    Serial.printf("threshold %s = %.3f\n", argv[0], v);
  }
  else if (!strcasecmp(cmd, "lora")) { loraBegin(); Serial.printf("LoRa re-init state=%d%s\n", loraInitState, loraOk ? " OK" : " FAILED"); }
  else if (!strcasecmp(cmd, "tx")) {
    int st = loraSendText(argc ? argv[0] : "HELLO");
    Serial.printf("TX %d (%s)\n", st, st == 0 ? "OK" : "error");
  }
  else if (!strcasecmp(cmd, "tele")) {
    if (argc && !strcasecmp(argv[0], "rate")) { if (argc > 1) telemRate = (uint32_t)max(100L, atol(argv[1])); }
    else if (argc) telemOn = !!strcasecmp(argv[0], "off");
    Serial.printf("telemetry %s every %lu ms\n", telemOn ? "ON" : "OFF", (unsigned long)telemRate);
  }
  else if (!strcasecmp(cmd, "rx")) {
    Serial.printf("rx count=%lu last: %s (rssi %.1f snr %.1f)\n", (unsigned long)loraRxCount, lastRxText[0] ? lastRxText : "(none)", lastRxRssi, lastRxSnr);
  }
  else if (!strcasecmp(cmd, "enc")) {
    if (argc && !strcasecmp(argv[0], "reset")) { encCount = 0; encPrevCount = 0; encRpm = 0; encOk = false; }
    else if (argc && !strcasecmp(argv[0], "cpr") && argc > 1) { encCpr = (float)atof(argv[1]); if (encCpr < 1.0f) encCpr = 1.0f; }
    else if (argc && !strcasecmp(argv[0], "inv") && argc > 1) encInvert = !strcasecmp(argv[1], "on");
    encPrint();
  }
  else if (!strcasecmp(cmd, "maw")) { motorAnalogTest(argc > 0 ? (uint8_t)constrain(atoi(argv[0]), 0, 255) : 160, argc > 1 ? (uint32_t)atol(argv[1]) : 800); }
  else if (!strcasecmp(cmd, "mspin")) { motorSpinFull(argc > 0 ? (uint32_t)atol(argv[0]) : 600); }
  else if (!strcasecmp(cmd, "mpins2")) motorProbe2();
  else if (!strcasecmp(cmd, "mpins")) motorProbe();
  else if (!strcasecmp(cmd, "encpoll")) {
    uint32_t ms = argc > 0 ? (uint32_t)atol(argv[0]) : 1500;
    uint8_t pwm = argc > 1 ? (uint8_t)constrain(atoi(argv[1]), 0, 255) : 0;
    encPollTest(ms, pwm);
  }
  else if (!strcasecmp(cmd, "encscan")) {
    uint32_t ms = argc > 0 ? (uint32_t)atol(argv[0]) : 3500;
    uint8_t pwm = argc > 1 ? (uint8_t)constrain(atoi(argv[1]), 0, 255) : 150;
    encScan(ms, pwm);
  }
  else if (!strcasecmp(cmd, "imureg") && argc) {
    uint8_t r = (uint8_t)strtol(argv[0], NULL, 0); uint8_t b[1] = {0};
    imuSpiRead(r, b, 1); Serial.printf("IMU reg 0x%02X = 0x%02X\n", r, b[0]);
  }
  else if (!strcasecmp(cmd, "imuw") && argc > 1) {
    uint8_t r = (uint8_t)strtol(argv[0], NULL, 0), v = (uint8_t)strtol(argv[1], NULL, 0);
    imuSpiWrite(r, v); Serial.printf("IMU reg 0x%02X <- 0x%02X\n", r, v);
  }
  else if (!strcasecmp(cmd, "imufix")) {
    // Re-run the QMI8658 init (power-cycles ALDO2 + applies the CTRL1 errata fix).
    imuBegin();
    Serial.printf("imufix: imuOk=%d who=0x%02X\n", imuOk, imuWhoAmI);
  }
  else if (!strcasecmp(cmd, "imudbg")) {
    uint8_t b[6] = {0};
    imuSpiRead(0x35, b, 6);
    float ax, ay, az, gx, gy, gz;
    imuReadAccelRaw(ax, ay, az); imuReadGyroRaw(gx, gy, gz);
    Serial.printf("IMU dbg bytes %02X %02X %02X %02X %02X %02X | accel LE %.3f %.3f %.3f g |g|=%.3f | gyro %.1f %.1f %.1f dps | attitude rel roll %.1f pitch %.1f yaw %.1f deg (up %+.2f,%+.2f,%+.2f)\n",
                  b[0], b[1], b[2], b[3], b[4], b[5], ax, ay, az, sqrtf(ax * ax + ay * ay + az * az), gx, gy, gz,
                  wrapDeg(attRollDeg - attRollTrim), wrapDeg(attPitchDeg - attPitchTrim), attYawDeg, imu.ux, imu.uy, imu.uz);
  }
  else if (!strcasecmp(cmd, "attreset")) {
    attLastMs = 0; attYawDeg = 0;
    Serial.println(F("attitude trim reset (current pose = 0,0,0)"));
  }
  else if (!strcasecmp(cmd, "calibrate")) {
    calibrateAll();
  }
  else if (!strcasecmp(cmd, "gpslog")) {
    if (argc) gpsLog = !!strcasecmp(argv[0], "off");
    Serial.printf("GPS NMEA echo %s\n", gpsLog ? "ON" : "OFF");
  }
  else if (!strcasecmp(cmd, "fast")) {
    if (argc && !strcasecmp(argv[0], "rate") && argc > 1) fastRateMs = (uint32_t)max(10L, atol(argv[1]));
    else if (argc) fastOn = !!strcasecmp(argv[0], "off");
    Serial.printf("fast binary telemetry %s, every %lu ms (%.1f Hz), sent=%lu\n", fastOn ? "ON" : "OFF", (unsigned long)fastRateMs, 1000.0f / fastRateMs, (unsigned long)fastCount);
  }
  else if (!strcasecmp(cmd, "m") || !strcasecmp(cmd, "motor")) {
    if (!argc) { Serial.printf("motor %s pwm=%u auto=%d\n", motorRunning ? "RUN" : "STOP", motorPwm, motorAuto); return; }
    if (!strcasecmp(argv[0], "fwd")) motorRun(false, motorPwm, argc > 1 ? (uint32_t)atol(argv[1]) : motorTimeout);
    else if (!strcasecmp(argv[0], "rev")) motorRun(true, motorPwm, argc > 1 ? (uint32_t)atol(argv[1]) : motorTimeout);
    else if (!strcasecmp(argv[0], "stop")) motorStop(nullptr);
    else if (!strcasecmp(argv[0], "auto")) { motorAuto = argc > 1 && !strcasecmp(argv[1], "on"); Serial.printf("motor auto %d\n", motorAuto); }
    else if (!strcasecmp(argv[0], "pwm")) { if (argc > 1) motorPwm = (uint8_t)constrain(atoi(argv[1]), 0, 255); Serial.printf("pwm=%u\n", motorPwm); }
  }
  else Serial.printf("unknown command '%s' (type help)\n", cmd);
}

/* ---------------------------- GPS echo + NMEA parse -------------------- */
static char *nmeaField(char *s, uint8_t idx) {
  char *p = s;
  for (uint8_t i = 0; i < idx; i++) {
    p = strchr(p, ',');
    if (!p) return (char *)"";
    p++;
  }
  return p;
}
static float nmeaCoord(const char *s, char hemi) {
  if (!s || !*s) return 0;
  float v = atof(s);
  int deg = (int)(v / 100.0f);
  float minutes = v - deg * 100.0f;
  float d = deg + minutes / 60.0f;
  if (hemi == 'S' || hemi == 'W') d = -d;
  return d;
}
// GGA -> fix quality, satellites used, lat/lon, altitude MSL
// GSV -> satellites in view (first sentence of each cycle)
static void nmeaParse(char *line) {
  if (line[0] != '$' || strlen(line) < 6) return;
  if (!strncmp(line + 3, "GGA,", 4)) {
    uint8_t fix = (uint8_t)atoi(nmeaField(line, 6));
    gpsFix = fix;
    gpsSats = (uint8_t)atoi(nmeaField(line, 7));
    if (fix > 0) {
      char *latS = nmeaField(line, 2), *ns = nmeaField(line, 3);
      char *lonS = nmeaField(line, 4), *ew = nmeaField(line, 5);
      gpsLat = nmeaCoord(latS, *ns);
      gpsLon = nmeaCoord(lonS, *ew);
      gpsAltM = atof(nmeaField(line, 9));
    }
  } else if (!strncmp(line + 3, "GSV,", 4)) {
    if (atoi(nmeaField(line, 2)) == 1) gpsView = (uint8_t)atoi(nmeaField(line, 3));
  }
}
void gpsPump() {
#if PIN_GPS_RX >= 0
  static char gbuf[160]; static uint8_t gl = 0;
  while (GPS.available()) {
    char c = GPS.read();
    if (c == '\n') {
      gbuf[gl] = 0;
      if (gl > 0) {
        char tmp[160]; snprintf(tmp, sizeof(tmp), "%s", gbuf);
        // NMEA arrives ~10 sentences/s: only echo when explicitly enabled so
        // USB-CDC debug output can never back-pressure the 50 Hz flight loop.
        if (gpsLog) Serial.printf("[GPS] %s\n", gbuf);
        nmeaParse(tmp);
      }
      gl = 0;
    }
    else if (c != '\r' && gl < sizeof(gbuf) - 1) gbuf[gl++] = c;
  }
#endif
}

/* ---------------------------- setup / loop ---------------------------- */
bool padEligible() {
  return flight.state == ST_IDLE && !sim.active && !bypassOn && !motorRunning &&
         !motorAuto && imuOk && bmeOk && bme.ok && loraOk;
}

bool padStill() {
  for (int i=0; i<24; ++i) {
    float x,y,z,p,q,r;
    if (!imuReadAccelRaw(x,y,z) || !imuReadGyroRaw(p,q,r)) return false;
    float g=sqrtf(x*x+y*y+z*z);
    if (!(g>0.9f && g<1.1f && fabsf(p)<3 && fabsf(q)<3 && fabsf(r)<3)) return false;
    delay(5);
  }
  return true;
}

// A short receive slot exists only on a provisioned idle vehicle. The ground
// station responds to the preceding beacon during this one.
bool pollPadRadio() {
  using namespace PadRadio;
  if (!enabled) return false;
  if (!padEligible()) {
    listening=false;
    previous[0]=current[0]=request[0]=0;
    return false;
  }
  uint32_t age=millis()-lastBeacon;
  if (request[0]) {
    listening=false;
    char reply[54];
    char result='M';
    if (age<100 && padStill() && padEligible()) result=calibrateAll()?'Y':'F';
    snprintf(reply,sizeof(reply),"DZ1A%s%c",request,result);
    request[0]=0;
    if (tag(reply,21,reply+21)) loraSendText(reply);
    return true;
  }
  if (age<55 && listening) return true;
  listening=false;
  if (age<1200) return false;
  if (age>2000) current[0]=0;
  memcpy(previous,current,17);
  uint8_t nonce[8]; esp_fill_random(nonce,sizeof(nonce));
  for (int i=0;i<8;++i) snprintf(current+2*i,3,"%02x",nonce[i]);
  char beacon[53];
  snprintf(beacon,sizeof(beacon),"DZ1B%s",current);
  listening=tag(beacon,20,beacon+20) && loraSendText(beacon)==RADIOLIB_ERR_NONE;
  lastBeacon=millis();
  return listening;
}

void setup() {
  PadRadio::initialize();
  motorSafeInit();                 // FIRST: motor stays off through boot (nSLEEP low, EN low)
  Serial.begin(115200);
  // Never let USB-CDC debug prints stall the flight loop when no PC is reading
  // COM8: drop tx bytes instead of blocking (LoRa telemetry is unaffected).
  Serial.setTxTimeoutMs(0);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);
  Serial.println();
  Serial.println(F("=== T-Beam Supreme Flight Computer - simulator & bring-up ==="));

  encBegin();
  pmuBegin();
  perBus.begin(PIN_OLED_SDA, PIN_OLED_SCL, 400000);
  perBus.setTimeOut(50);
  oledBegin();
  bmeBegin();
  imuBegin();
  mpuBegin();

  motorSafeInit();                 // re-assert safe idle after sensor init (from working motor test)

  loraBegin();
#if PIN_GPS_RX >= 0
  GPS.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
#endif

  Recorder::begin();
  flight.stateSince = millis();
  pmuPoll();                       // fresh battery/rail values for the first telemetry packet
  envPoll();                       // fresh BME280 temp / pressure / baro altitude
  printStatus();
  printHelp();
  Serial.print(F("> "));
  if (oledOk) drawScreen();
  sendTelemetry(true);
}

void loop() {
  uint32_t now = millis();

  // 1) serial console
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[lineLen] = 0;
      if (lineLen) { processLine(lineBuf); Serial.print(F("> ")); }
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
  }

  // 2) flight loop at 50 Hz. Sources: simulator > bypass sample > real sensors.
  //    Only live states (ARMED..DESCENT) are fed. In IDLE/LANDED nothing is
  //    sampled, so bypass can never move the displayed values while idle.
  static uint32_t fsmLast = 0;
  if (now - fsmLast >= 20) {
    fsmLast = now;
    SensorSample s = {0, 0, false};
    bool have = false;
    if (sim.active) have = simStep(now, s);
    else {
      bool liveState = (flight.state == ST_ARMED || flight.state == ST_BURN || flight.state == ST_COAST || flight.state == ST_DESCENT);
      if (liveState) {
        if (bypassOn) { s.accelGup = fakeAccelG; s.altM = fakeAltM; s.valid = true; have = true; }  // full synthetic sample
        else have = readSensors(s);
      }
    }
    if (have) {
      FlightState before = flight.state;
      flight.update(s);
      if (flight.state != before) {
        Serial.printf("[FSM] %s -> %s  (t=%+.2f s  alt %.2f m  peak %.2f m)\n", STATE_NAME[before], STATE_NAME[flight.state],
                      s.accelGup, s.altM, flight.peakAlt);
        if (flight.state == ST_LANDED) motorStop("landed");   // sim keeps running until 'reset'
        // auto recovery motor: spin on arming (fold/deploy mechanism), stop at burnout
        if (motorAuto && flight.state == ST_ARMED) motorRun(false, motorPwm, motorTimeout);
        if (motorAuto && (flight.state == ST_BURN || flight.state == ST_COAST)) { /* keep running until timeout */ }
        sendTelemetry(true);
      }
    }
  }

  // 3) motor timeout + encoder speed measurement.
  //    Use a FRESH timestamp here: a motor command processed earlier in this loop
  //    iteration sets motorStart > now, and (now - motorStart) would underflow
  //    to ~4e9 and stop the motor instantly (intermittently, depending on ms tick).
  uint32_t tnow = millis();
  if (motorRunning && tnow - motorStart >= motorTimeout) motorStop("timeout");
  encUpdate(tnow);

  // 4) LoRa: receive when idle, telemetry broadcast, display refresh
  loraPollRx();
  gpsPump();
  envPoll();
  attitudeUpdate();
#ifdef DARC_RECORDER
  if (!sim.active && !bypassOn) {
    Recorder::sample(millis(), flight.state, padDistM(), padPeakM(), liveAccelG,
                     wrapDeg(attRollDeg-attRollTrim), wrapDeg(attPitchDeg-attPitchTrim),
                     wrapDeg(attYawDeg), encCount);
  }
#endif
  if (!pollPadRadio()) {
    sendTelemetry();
    sendFastTelemetry();
  }
  // 2 Hz housekeeping: OLED refresh + PMU (I2C) polling. Keeping pmuPoll out
  // of the hot path cuts ~3-5 ms of I2C from every flight-loop iteration.
  if (now - displayMs >= 500) {
    displayMs = now;
    pmuPoll();
    if (oledOk) drawScreen();
  }
  delay(0);
}
