#pragma once
#include <stdint.h>

// Saved in NVS. Changed from the browser (SET_ROLES / SET_CFG / SET_ID).
struct Settings {
  uint8_t leftId = 1;
  uint8_t rightId = 2;
  uint16_t maxSpeed = 2400;   // steps/s at 100 % (4096 steps = one turn)
  uint8_t acc = 50;           // servo acceleration register: x100 steps/s^2, 0 = no ramp
  bool invL = false;          // mirrored mounting: one side usually runs reversed
  bool invR = true;
  uint16_t timeoutMs = 500;   // wheels stop this long after the last drive command
  uint8_t tempLimit = 70;     // deg C
};

void loadSettings(Settings &s);
void saveSettings(const Settings &s);
// Clamps to sane ranges; false if something was out of range.
bool sanitize(Settings &s);
