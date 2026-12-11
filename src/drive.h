#pragma once
// Two-wheel drive on two ST3215 servos in velocity mode.

#include <Arduino.h>
#include "settings.h"
#include "st3215.h"

struct Wheel {
  const char *name;
  uint8_t id = 0;
  int sign = 1;                // -1: mounted mirrored
  bool present = false;
  bool torque = false;
  uint8_t fails = 0;           // consecutive failed reads
  ST3215State st;              // last good reading
  uint32_t reads = 0, errors = 0;
  int sent = 0;                // last speed command, steps/s (motor direction)
  uint32_t hotSinceMs = 0;     // 0: not over the limit
  bool hot = false;            // over the limit right now
};

struct DriveStatus {
  int16_t cmdL = 0, cmdR = 0;  // per mille, as received
  bool stale = true;
  uint8_t fault = 0;           // FAULT_*
  uint8_t faultSide = 0;       // 0 left, 1 right
  bool busy = false;
};

class Drive {
 public:
  void begin(Settings *s);
  void loop();                       // call from loop()
  void handle(const uint8_t *d, uint8_t len);   // one command frame
  const Wheel &left() const { return w_[0]; }
  const Wheel &right() const { return w_[1]; }
  const DriveStatus &status() const { return ds_; }
  ST3215 &bus() { return bus_; }
  void scan();                       // public for the serial console

 private:
  void tick();
  void applySettings(bool force);
  bool configure(Wheel &w);
  void readWheel(Wheel &w, uint32_t now);
  void stopNow();
  void wiggle(uint8_t id);
  void setId(uint8_t oldId, uint8_t newId);
  void sendTelemetry();
  void sendCfg();
  void sendResult(uint8_t op, uint8_t code, uint8_t a, uint8_t b);
  void sendBurst(const uint8_t *d, size_t n);

  ST3215 bus_;
  Settings *S_ = nullptr;
  Wheel w_[2];
  DriveStatus ds_;
  bool faultLatched_ = false;
  uint32_t lastTickMs_ = 0, lastTelemMs_ = 0, lastHotplugMs_ = 0;
};

extern Drive drive;
