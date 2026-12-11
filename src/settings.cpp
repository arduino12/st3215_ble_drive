#include "settings.h"
#include <Arduino.h>
#include <Preferences.h>

static const uint8_t SETTINGS_VERSION = 1;

bool sanitize(Settings &s) {
  Settings d;
  bool ok = true;
#define FIX(bad, field) if (bad) { s.field = d.field; ok = false; }
  FIX(s.leftId > 253, leftId);
  FIX(s.rightId > 253, rightId);
  FIX(s.maxSpeed < 50 || s.maxSpeed > 4000, maxSpeed);
  FIX(s.acc > 254, acc);
  FIX(s.timeoutMs < 150 || s.timeoutMs > 5000, timeoutMs);
  FIX(s.tempLimit < 40 || s.tempLimit > 90, tempLimit);
#undef FIX
  return ok;
}

void loadSettings(Settings &s) {
  Preferences p;
  s = Settings();
  // Read-write: a read-only open logs an error on first boot (no namespace yet).
  if (!p.begin("drive", false)) return;
  if (p.getUChar("ver", 0) == SETTINGS_VERSION && p.getBytesLength("s") == sizeof(Settings)) {
    p.getBytes("s", &s, sizeof(Settings));
    if (!sanitize(s)) Serial.println("[cfg] stored settings out of range, fixed");
  }
  p.end();
}

void saveSettings(const Settings &s) {
  Preferences p;
  if (!p.begin("drive", false)) return;
  p.putUChar("ver", SETTINGS_VERSION);
  p.putBytes("s", &s, sizeof(Settings));
  p.end();
}
