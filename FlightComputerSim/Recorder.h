#pragma once
#include <Arduino.h>
#if __has_include("EnableRecorder.h")
#define DARC_RECORDER
#endif
#ifdef DARC_RECORDER
#include <LittleFS.h>
#include <atomic>
namespace Recorder {
struct Row {
  uint32_t ms;
  uint8_t state;
  float alt, peak, accel, roll, pitch, yaw;
  int32_t encoder;
};
static QueueHandle_t queue;
static std::atomic<unsigned> dropped{0};
static std::atomic<bool> failed{false}, busy{false};
static bool mounted;

static void writer(void *) {
  Row r;
  File file;
  uint32_t lastFlush = 0;
  unsigned next = 1;
  for (;;) {
    if (xQueueReceive(queue, &r, portMAX_DELAY) != pdTRUE) continue;
    if (!failed && !file && r.state > 0 && r.state < 5) {
      char path[32];
      do {
        snprintf(path, sizeof(path), "/flight-%u.csv", next++);
      } while (LittleFS.exists(path));
      file = LittleFS.open(path, FILE_APPEND);
      if (!file || !file.println("uptime_s,flight_state,alt_m,peak_m,accel_g,roll_deg,pitch_deg,yaw_deg,enc_count,dropped")) failed = true;
    }
    if (file && r.state && !failed) {
      char row[196];
      int len = snprintf(row,sizeof(row),"%lu.%03lu,%u,%.2f,%.2f,%.3f,%.1f,%.1f,%.1f,%ld,%u\n",
        (unsigned long)(r.ms/1000),(unsigned long)(r.ms%1000),r.state,r.alt,r.peak,r.accel,
        r.roll,r.pitch,r.yaw,(long)r.encoder,dropped.load());
      if (len <= 0 || len >= (int)sizeof(row) || file.write((uint8_t*)row,len) != (size_t)len) failed = true;
      if (r.ms-lastFlush >= 1000) { file.flush(); lastFlush = r.ms; }
    }
    if (failed || r.state == 0 || r.state == 5) {
      if (file) file.close();
      busy = false;
    }
  }
}

static void begin() {
  mounted = LittleFS.begin(false);
  if (!mounted) { failed = true; return; }
  queue = xQueueCreate(48,sizeof(Row));
  if (!queue || xTaskCreate(writer,"flightlog",6144,nullptr,1,nullptr) != pdPASS) failed = true;
}
static void sample(uint32_t now, uint8_t state, float alt, float peak, float accel,
                   float roll, float pitch, float yaw, int32_t encoder) {
  static uint32_t last = 0;
  static uint8_t prev = 0;
  if (failed || (state == prev && (state == 0 || state == 5 || now-last < 100))) return;
  Row r{now,state,alt,peak,accel,roll,pitch,yaw,encoder};
  busy = true;
  if (xQueueSend(queue,&r,0) != pdTRUE) { ++dropped; return; }
  last = now;
  prev = state;
}
static void inspect(const char *arg) {
  Serial.printf("Recorder mounted=%d failed=%d dropped=%u busy=%d\n",mounted,failed.load(),dropped.load(),busy.load());
  if (!mounted || busy || (queue && uxQueueMessagesWaiting(queue))) return;
  if (!*arg) {
    File root = LittleFS.open("/");
    for (File f = root.openNextFile(); f; f = root.openNextFile())
      if (String(f.name()).startsWith("flight-")) Serial.println(f.name());
    return;
  }
  char *end;
  unsigned long id = strtoul(arg,&end,10);
  if (!id || *end) return;
  char path[32];
  snprintf(path,sizeof(path),"/flight-%lu.csv",id);
  File file = LittleFS.open(path,FILE_READ);
  if (!file) return;
  Serial.println("--- CSV BEGIN ---");
  uint8_t buf[256];
  while (file.available()) {
    size_t n = file.read(buf,sizeof(buf));
    if (!n) break;
    Serial.write(buf,n);
    delay(1);
  }
  Serial.println("--- CSV END ---");
}
}
#else
namespace Recorder {
static void begin() {}
static void inspect(const char *) { Serial.println("Recorder disabled"); }
}
#endif
