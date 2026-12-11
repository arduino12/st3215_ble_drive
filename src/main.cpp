// st3215_ble_drive - two-wheel robot on two ST3215 bus servos (velocity mode)
// on a Waveshare Servo Driver with ESP32, driven from a Web Bluetooth page.
//
//   BLE "ST3215 Drive XXXX": drive commands in, telemetry out (PROTOCOL.md)
//   Page: docs/index.html (GitHub Pages)
//
// Serial console (115200): scan | id <old> <new> | roles <left> <right> |
//                          wiggle <id> | torque 0/1 | status
//
// Arad.E 2026

#include <Arduino.h>

#include "ble_link.h"
#include "config.h"
#include "drive.h"
#include "protocol.h"
#include "settings.h"
#include "ui.h"

static Settings settings;

static void printStatus() {
  const DriveStatus &s = drive.status();
  Serial.printf("%s, %u client(s), cmd L %d R %d%s, fault %d\n", ble::deviceName(), ble::clients(), s.cmdL,
                s.cmdR, s.stale ? " (stale)" : "", s.fault);
  Serial.printf("roles L=ID%d R=ID%d, max %u steps/s, acc %u, inv %d/%d, timeout %u ms, limit %u C\n",
                settings.leftId, settings.rightId, settings.maxSpeed, settings.acc, settings.invL, settings.invR,
                settings.timeoutMs, settings.tempLimit);
  for (const Wheel *w : {&drive.left(), &drive.right()}) {
    if (!w->present) {
      Serial.printf("  %-5s ID%d missing\n", w->name, w->id);
      continue;
    }
    Serial.printf("  %-5s ID%d %.1f V %d C speed %d load %d status 0x%02X reads %lu errors %lu\n", w->name, w->id,
                  w->st.voltage, w->st.temp, w->st.speed, w->st.load, w->st.status, (unsigned long)w->reads,
                  (unsigned long)w->errors);
  }
}

static void consoleLoop() {
  static char line[48];
  static uint8_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (n < sizeof(line) - 1) line[n++] = c;
      continue;
    }
    if (!n) continue;
    line[n] = 0;
    n = 0;
    int a = -1, b = -1;
    char cmd[12] = "";
    sscanf(line, "%11s %d %d", cmd, &a, &b);
    uint8_t f[3] = {0, (uint8_t)a, (uint8_t)b};
    if (!strcmp(cmd, "scan")) drive.scan();
    else if (!strcmp(cmd, "status")) printStatus();
    else if (!strcmp(cmd, "id") && a >= 0 && b >= 0) { f[0] = OP_SET_ID; drive.handle(f, 3); }
    else if (!strcmp(cmd, "roles") && a >= 0 && b >= 0) { f[0] = OP_SET_ROLES; drive.handle(f, 3); }
    else if (!strcmp(cmd, "wiggle") && a >= 0) { f[0] = OP_WIGGLE; drive.handle(f, 2); }
    else if (!strcmp(cmd, "torque") && a >= 0) { f[0] = OP_TORQUE; drive.handle(f, 2); }
    else Serial.println("commands: scan | id <old> <new> | roles <left> <right> | wiggle <id> | torque 0/1 | status");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.printf("\nst3215_ble_drive %s\n", FW_VERSION);
  uiBegin();
  loadSettings(settings);
  ble::begin();
  drive.begin(&settings);
  printStatus();
}

void loop() {
  ble::poll();
  drive.loop();
  uiLoop();
  consoleLoop();
  delay(1);
}
