/* =====================================================================
 * LoRa Ground Receiver (optional second T-Beam Supreme / ESP32+SX1262)
 * ---------------------------------------------------------------------
 * Listens for the flight computer's LoRa telemetry ("FC,state,src,...")
 * and prints each packet to USB serial as a '$FC,...' line that the PC
 * Ground Station (GroundStation.ps1) understands directly. So:
 *
 *   [Flight computer] --LoRa 915MHz--> [this receiver] --USB--> Ground Station
 *
 * Also prints every received packet as "[LORA RX] ..." for debugging.
 * Radio settings MUST match FlightComputerSim.ino:
 *   915 MHz, SF7, BW 500 kHz, CR 4/8, preamble 8, sync 0x12, +20 dBm
 * Pins (T-Beam Supreme SX1262): NSS 10, DIO1 1, RST 5, BUSY 4,
 *   SCK 12, MISO 13, MOSI 11
 * Board: ESP32S3 Dev Module, USB CDC On Boot: Enabled
 * Library: RadioLib by Jan Gromes
 * ===================================================================== */

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>

#define PIN_LORA_BUSY   4
#define PIN_LORA_NSS   10
#define PIN_LORA_MOSI  11
#define PIN_LORA_SCK   12
#define PIN_LORA_MISO  13
#define PIN_LORA_RST    5
#define PIN_LORA_DIO1   1

#define LORA_FREQ_MHZ  915.0
#define LORA_SF        7
#define LORA_BW_KHZ    500.0f
#define LORA_CR        8
#define LORA_PREAMBLE  8
#define LORA_SYNC     0x12

SX1262 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO1, PIN_LORA_RST, PIN_LORA_BUSY, SPI);
volatile bool rxFlag = false;
void onRx() { rxFlag = true; }
uint8_t buf[256];
uint32_t rxCount = 0, rxErrors = 0, lastMs = 0;

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);
  Serial.println();
  Serial.println(F("=== T-Beam Supreme LoRa Ground Receiver ==="));
  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
  ConfigLoRa_t cfg;
  cfg.frequency = RADIOLIB_UNIT_MEGA(LORA_FREQ_MHZ);
  cfg.bandwidth = RADIOLIB_UNIT_KILO(LORA_BW_KHZ);
  cfg.spreadingFactor = LORA_SF;
  cfg.codingRate = LORA_CR;
  cfg.syncWord = LORA_SYNC;
  cfg.power = 14;
  cfg.preambleLength = LORA_PREAMBLE;
  radio.setDio1Action(onRx);
  int st = radio.begin(cfg);
  if (st == RADIOLIB_ERR_NONE) st = radio.startReceive();
  Serial.printf("LoRa %s (init=%d) - listening %.0f MHz SF%d BW%.0f CR4/%d\n", st == RADIOLIB_ERR_NONE ? "OK" : "FAILED", st, LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ, LORA_CR);
}

void loop() {
  if (rxFlag) {
    rxFlag = false;
    size_t len = radio.getPacketLength();
    if (len > sizeof(buf)) len = sizeof(buf);
    int st = radio.readData(buf, len);
    if (st == RADIOLIB_ERR_NONE) {
      float rssi = radio.getRSSI(), snr = radio.getSNR();
      size_t n = min(len, sizeof(buf) - 1);
      buf[n] = 0;
      rxCount++;
      char *p = (char *)buf;
      Serial.printf("[LORA RX] #%lu RSSI %.1f dBm SNR %.1f dB len %u: %s\n", (unsigned long)rxCount, rssi, snr, (unsigned)n, p);
      // Translate the compact air payload "FC,state,src,accel,alt,peak,vbat,vbus,soc,t"
      // into the full ground-station line.
      if (!strncmp(p, "FC,", 3)) {
        char *f[12]; int nf = 0;
        char *tok = strtok(p, ",");
        while (tok && nf < 12) { f[nf++] = tok; tok = strtok(NULL, ","); }
        if (nf >= 10) {
          double tsec = atof(f[9]);
          Serial.printf("$FC,%s,%s,%s,%s,%s,%s,%s,0.00,%s,%.0f,0,0,1,0,0,%lu,%.1f,%.1f,0,0,0,0.00,0\n",
                        f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], tsec * 1000.0,
                        (unsigned long)rxCount, rssi, snr);
        }
      }
    } else {
      rxErrors++;
      Serial.printf("[LORA RX] readData error %d\n", st);
    }
    radio.clearIrqFlags(RADIOLIB_IRQ_RX_DEFAULT_FLAGS | RADIOLIB_IRQ_TX_DONE);
    rxFlag = false;
    radio.startReceive();
  }
  if (millis() - lastMs > 10000) {
    lastMs = millis();
    Serial.printf("[STATUS] rx=%lu errors=%lu\n", (unsigned long)rxCount, (unsigned long)rxErrors);
  }
  delay(1);
}
