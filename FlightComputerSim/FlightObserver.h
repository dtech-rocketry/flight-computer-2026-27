#pragma once
#include <stdint.h>
#include <math.h>
// Include after the host or Arduino millis() declaration.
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
