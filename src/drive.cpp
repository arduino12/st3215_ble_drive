#include "drive.h"

#include "ble_link.h"
#include "config.h"
#include "protocol.h"

Drive drive;

static void put16(uint8_t *p, int v) {
  p[0] = v & 0xFF;
  p[1] = (v >> 8) & 0xFF;
}

void Drive::begin(Settings *s) {
  S_ = s;
  w_[0].name = "left";
  w_[1].name = "right";
  bus_.begin(Serial1, PIN_SERVO_RX, PIN_SERVO_TX, SERVO_BAUD);
  applySettings(true);
  lastTickMs_ = lastHotplugMs_ = millis();
}

// IDs, directions and acceleration from the settings. force: configure both
// motors again (after an ID write, the motor behind an ID may have changed).
void Drive::applySettings(bool force) {
  const uint8_t ids[2] = {S_->leftId, S_->rightId};
  const bool inv[2] = {S_->invL, S_->invR};
  for (int i = 0; i < 2; i++) {
    Wheel &w = w_[i];
    bool idChanged = w.id != ids[i];
    if (idChanged && w.present) bus_.setSpeed(w.id, 0);   // the motor that leaves this role stops
    w.id = ids[i];
    w.sign = inv[i] ? -1 : 1;
    if (force || idChanged || !w.present) configure(w);
    else bus_.setAcceleration(w.id, S_->acc);
  }
}

// The mode register lives in RAM while the EEPROM is locked, so it is written
// every time: a servo that lost power comes back in its EEPROM mode.
bool Drive::configure(Wheel &w) {
  w.present = false;
  w.torque = false;
  w.fails = 0;
  w.sent = 0;
  w.hot = false;
  w.hotSinceMs = 0;
  if (!bus_.ping(w.id, 3000)) return false;
  ST3215State s;
  if (!bus_.setMode(w.id, ST_MODE_VELOCITY) || !bus_.setAcceleration(w.id, S_->acc) ||
      !bus_.setSpeed(w.id, 0) || !bus_.setTorque(w.id, true) || !bus_.readState(w.id, s)) {
    Serial.printf("[motor] %s ID%d: configure failed\n", w.name, w.id);
    return false;
  }
  w.st = s;
  w.torque = true;
  w.present = true;
  Serial.printf("[motor] %s = ID%d, %.1f V, %d C\n", w.name, w.id, s.voltage, s.temp);
  return true;
}

void Drive::stopNow() {
  uint8_t ids[2];
  int sp[2] = {0, 0};
  uint8_t n = 0;
  for (Wheel &w : w_) {
    if (w.present) ids[n++] = w.id;
    w.sent = 0;
  }
  if (n) bus_.syncSpeed(ids, n, sp);
}

void Drive::loop() {
  ble::Frame f;
  while (ble::popCommand(f)) handle(f.d, f.len);
  uint32_t now = millis();
  if (now - lastTickMs_ >= CTRL_PERIOD_MS) {
    lastTickMs_ = now;   // no catch-up after a long scan
    tick();
  }
  if (now - lastTelemMs_ >= TELEM_PERIOD_MS) {
    lastTelemMs_ = now;
    sendTelemetry();
  }
}

void Drive::readWheel(Wheel &w, uint32_t now) {
  ST3215State s;
  w.reads++;
  if (bus_.readState(w.id, s)) {
    w.st = s;
    w.fails = 0;
    // A single corrupted reply must not fault the robot: the limit has to
    // hold for TEMP_FAULT_MS of consecutive good readings.
    if (s.temp >= S_->tempLimit) {
      if (!w.hotSinceMs) w.hotSinceMs = now | 1;
      w.hot = true;
    } else {
      w.hotSinceMs = 0;
      w.hot = false;
    }
    return;
  }
  w.errors++;
  if (++w.fails < FAIL_LIMIT) return;
  w.present = false;
  w.torque = false;
  w.hot = false;
  w.hotSinceMs = 0;
  Serial.printf("[motor] %s ID%d stopped answering\n", w.name, w.id);
  if ((ds_.cmdL || ds_.cmdR) && !faultLatched_) {
    faultLatched_ = true;
    ds_.fault = FAULT_LOST;
    ds_.faultSide = &w - w_;
  }
}

void Drive::tick() {
  uint32_t now = millis();

  int16_t l, r;
  uint32_t at;
  ble::lastDrive(l, r, at);
  // Signed age: the BLE task may stamp `at` after `now` was taken.
  bool fresh = at && ble::connected() && (int32_t)(now - at) < (int32_t)S_->timeoutMs;
  if (!fresh) l = r = 0;
  l = constrain(l, -1000, 1000);
  r = constrain(r, -1000, 1000);
  ds_.cmdL = l;
  ds_.cmdR = r;
  ds_.stale = !fresh;

  // Faults: latched until the cause is gone AND the command is back at 0, so
  // the robot never jumps off by itself.
  if (!faultLatched_) {
    for (int i = 0; i < 2; i++) {
      const Wheel &w = w_[i];
      if (w.present && w.hotSinceMs && now - w.hotSinceMs >= TEMP_FAULT_MS) {
        faultLatched_ = true;
        ds_.fault = FAULT_OVERHEAT;
        ds_.faultSide = i;
        Serial.printf("[fault] %s ID%d over %d C\n", w.name, w.id, S_->tempLimit);
        break;
      }
    }
  }
  if (faultLatched_) {
    const Wheel &w = w_[ds_.faultSide];
    bool gone = ds_.fault != FAULT_OVERHEAT || !w.present || w.st.temp <= S_->tempLimit - TEMP_HYST;
    if (gone && !l && !r) {
      faultLatched_ = false;
      ds_.fault = FAULT_NONE;
    } else {
      l = r = 0;
    }
  }

  const int16_t cmd[2] = {l, r};
  uint8_t ids[2];
  int sp[2];
  uint8_t n = 0;
  for (int i = 0; i < 2; i++) {
    Wheel &w = w_[i];
    if (!w.present) continue;
    int target = (int)((long)cmd[i] * S_->maxSpeed / 1000) * w.sign;
    if (target && !w.torque) w.torque = bus_.setTorque(w.id, true);
    // Torque off and standing: leave the wheel free.
    if (!w.torque) continue;
    ids[n] = w.id;
    sp[n++] = target;
    w.sent = target;
  }
  if (n) bus_.syncSpeed(ids, n, sp);

  for (Wheel &w : w_)
    if (w.present) readWheel(w, now);

  // A motor plugged in (or powered) later is picked up, but never mid-drive.
  if (now - lastHotplugMs_ >= HOTPLUG_MS) {
    lastHotplugMs_ = now;
    if (!l && !r)
      for (Wheel &w : w_)
        if (!w.present) configure(w);
  }
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

void Drive::handle(const uint8_t *d, uint8_t len) {
  switch (d[0]) {
    case OP_STOP:
      stopNow();
      break;
    case OP_SCAN:
      scan();
      break;
    case OP_SET_ID:
      if (len >= 3) setId(d[1], d[2]);
      else sendResult(OP_SET_ID, RES_BAD_ARGS, 0, 0);
      break;
    case OP_SET_ROLES:
      if (len >= 3 && d[1] <= ST_MAX_ID && d[2] <= ST_MAX_ID && d[1] != d[2]) {
        S_->leftId = d[1];
        S_->rightId = d[2];
        saveSettings(*S_);
        applySettings(false);
        sendCfg();
        sendResult(OP_SET_ROLES, RES_OK, d[1], d[2]);
      } else {
        sendResult(OP_SET_ROLES, RES_BAD_ARGS, len >= 2 ? d[1] : 0, len >= 3 ? d[2] : 0);
      }
      break;
    case OP_SET_CFG: {
      if (len < 9) {
        sendResult(OP_SET_CFG, RES_BAD_ARGS, 0, 0);
        break;
      }
      Settings s = *S_;
      s.maxSpeed = d[1] | (d[2] << 8);
      s.acc = d[3];
      s.invL = d[4] & 1;
      s.invR = (d[4] >> 1) & 1;
      s.timeoutMs = d[5] | (d[6] << 8);
      s.tempLimit = d[7];
      if (!sanitize(s)) {
        sendResult(OP_SET_CFG, RES_BAD_ARGS, 0, 0);
        sendCfg();
        break;
      }
      *S_ = s;
      saveSettings(*S_);
      applySettings(false);
      sendCfg();
      sendResult(OP_SET_CFG, RES_OK, 0, 0);
      break;
    }
    case OP_GET_CFG:
      sendCfg();
      break;
    case OP_TORQUE:
      if (len < 2) break;
      for (Wheel &w : w_) {
        if (!w.present) continue;
        if (!d[1]) bus_.setSpeed(w.id, 0);
        if (bus_.setTorque(w.id, d[1] != 0)) w.torque = d[1] != 0;
        w.sent = 0;
      }
      sendResult(OP_TORQUE, RES_OK, d[1] != 0, 0);
      break;
    case OP_WIGGLE:
      if (len >= 2) wiggle(d[1]);
      break;
    default:
      Serial.printf("[ble] unknown op 0x%02X\n", d[0]);
  }
  // Long bus operations: don't let the next tick think a reply is overdue.
  lastTickMs_ = millis();
}

void Drive::scan() {
  stopNow();
  ds_.busy = true;
  sendTelemetry();
  uint8_t garbled[16], ng = 0, found = 0;
  Serial.println("[scan] IDs 0-253...");
  for (int id = 0; id <= ST_MAX_ID; id++) {
    if (!bus_.ping(id, SCAN_PING_US)) {
      // Bytes but no valid reply: usually two motors answering one ID.
      if (bus_.lastRxBytes() > 0 && ng < sizeof(garbled)) garbled[ng++] = id;
      continue;
    }
    // Two motors on one ID answer a ping in unison but garble longer replies.
    ST3215State s;
    if (!bus_.readState(id, s) && !bus_.readState(id, s)) {
      if (ng < sizeof(garbled)) garbled[ng++] = id;
      continue;
    }
    uint8_t fw[5] = {0}, mode = 0xFF, torque = 0xFF;
    bus_.read(id, ST_REG_FW_MAJOR, 5, fw);
    bus_.read(id, ST_REG_OPERATION_MODE, 1, &mode);
    bus_.read(id, ST_REG_TORQUE_SWITCH, 1, &torque);
    uint8_t f[11] = {EV_MOTOR, (uint8_t)id, (uint8_t)lroundf(s.voltage * 10), (uint8_t)s.temp,
                     mode, torque, fw[0], fw[1], 0, 0, s.status};
    put16(f + 8, s.pos);
    sendBurst(f, sizeof(f));
    found++;
    Serial.printf("[scan] ID%d  %.1f V  %d C  mode %d  fw %d.%d\n", id, s.voltage, s.temp, mode, fw[0], fw[1]);
  }
  uint8_t f[3 + sizeof(garbled)] = {EV_SCAN_DONE, found, ng};
  memcpy(f + 3, garbled, ng);
  sendBurst(f, 3 + ng);
  Serial.printf("[scan] %d motor(s), %d garbled ID(s)\n", found, ng);
  ds_.busy = false;
}

// Same sequence as ST3215::changeId, with result codes for the browser.
void Drive::setId(uint8_t oldId, uint8_t newId) {
  auto done = [&](uint8_t code) {
    Serial.printf("[id] %d -> %d: code %d\n", oldId, newId, code);
    sendResult(OP_SET_ID, code, oldId, newId);
  };
  if (oldId > ST_MAX_ID || newId > ST_MAX_ID || oldId == newId) return done(RES_BAD_ARGS);
  stopNow();
  if (!bus_.ping(oldId, 5000)) return done(bus_.lastRxBytes() ? RES_GARBLED : RES_NO_REPLY);
  // Two motors on the old ID would BOTH take the new ID.
  ST3215State s;
  if (!bus_.readState(oldId, s) && !bus_.readState(oldId, s)) return done(RES_GARBLED);
  if (bus_.ping(newId, 5000)) return done(RES_ID_IN_USE);
  if (!bus_.write8(oldId, ST_REG_WRITE_LOCK, 0)) return done(RES_UNLOCK_FAILED);
  // The reply to the ID write comes from the new ID (or not at all): ignore it.
  bus_.write8(oldId, ST_REG_ID, newId);
  delay(50);
  if (!bus_.write8(newId, ST_REG_WRITE_LOCK, 1)) return done(RES_LOCK_FAILED);
  if (!bus_.ping(newId, 5000)) return done(RES_VERIFY_FAILED);
  // Roles stay with the IDs: whichever motor now has the left ID is left.
  applySettings(true);
  done(RES_OK);
}

// Spin one motor back and forth so you can see which one it is. The motor's
// own mode, acceleration and torque are put back afterwards.
void Drive::wiggle(uint8_t id) {
  stopNow();
  if (id > ST_MAX_ID || !bus_.ping(id, 3000)) return sendResult(OP_WIGGLE, RES_NO_REPLY, id, 0);
  uint8_t mode = ST_MODE_VELOCITY, torque = 1, acc = S_->acc;
  bus_.read(id, ST_REG_OPERATION_MODE, 1, &mode);
  bus_.read(id, ST_REG_TORQUE_SWITCH, 1, &torque);
  bus_.read(id, ST_REG_ACCELERATION, 1, &acc);
  bus_.setMode(id, ST_MODE_VELOCITY);
  bus_.setAcceleration(id, 100);
  bus_.setTorque(id, true);
  for (int k = 0; k < 2; k++) {
    bus_.setSpeed(id, WIGGLE_SPEED);
    delay(WIGGLE_MS);
    bus_.setSpeed(id, -WIGGLE_SPEED);
    delay(WIGGLE_MS);
  }
  bus_.setSpeed(id, 0);
  delay(80);
  bus_.setAcceleration(id, acc);
  if (mode != ST_MODE_VELOCITY) {
    // Position mode would drive back to its old target: make the target "here".
    int pos;
    if (bus_.readPosition(id, pos)) bus_.write16(id, ST_REG_TARGET_POSITION, pos);
    bus_.setMode(id, mode);
  }
  bus_.setTorque(id, torque != 0);
  for (Wheel &w : w_)
    if (w.present && w.id == id) w.torque = torque != 0;
  sendResult(OP_WIGGLE, RES_OK, id, 0);
}

// ---------------------------------------------------------------------------
// Frames to the browser
// ---------------------------------------------------------------------------

void Drive::sendBurst(const uint8_t *d, size_t n) {
  ble::send(d, n);
  delay(8);   // a scan result burst must not run the BLE stack out of buffers
}

void Drive::sendResult(uint8_t op, uint8_t code, uint8_t a, uint8_t b) {
  uint8_t f[5] = {EV_RESULT, op, code, a, b};
  sendBurst(f, sizeof(f));
}

void Drive::sendCfg() {
  uint8_t f[13] = {EV_CFG, S_->leftId, S_->rightId, 0, 0, S_->acc,
                   (uint8_t)((S_->invL ? 1 : 0) | (S_->invR ? 2 : 0)), 0, 0, S_->tempLimit,
                   FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH};
  put16(f + 3, S_->maxSpeed);
  put16(f + 7, S_->timeoutMs);
  sendBurst(f, sizeof(f));
}

void Drive::sendTelemetry() {
  if (!ble::connected()) return;
  for (int i = 0; i < 2; i++) {
    const Wheel &w = w_[i];
    uint8_t f[17] = {EV_TELEM, (uint8_t)i,
                     (uint8_t)((w.present ? TF_PRESENT : 0) | (w.torque ? TF_TORQUE : 0) | (w.hot ? TF_HOT : 0)),
                     w.id};
    if (w.present) {
      f[4] = (uint8_t)lroundf(w.st.voltage * 10);
      f[5] = (uint8_t)w.st.temp;
      put16(f + 6, w.st.speed * w.sign);     // + = this wheel drives forward
      put16(f + 8, w.st.load * w.sign);
      put16(f + 10, w.st.currentMa);
      f[12] = w.st.status;
      put16(f + 13, w.st.pos);
    }
    put16(f + 15, w.errors > 0xFFFF ? 0xFFFF : w.errors);
    ble::send(f, sizeof(f));
  }
  uint32_t up = millis() / 1000;
  uint8_t f[11] = {EV_STATE, 0, 0, 0, 0,
                   (uint8_t)((ds_.stale ? SF_STALE : 0) | (faultLatched_ ? SF_FAULT : 0) | (ds_.busy ? SF_BUSY : 0)),
                   ds_.fault, ds_.faultSide, 0, 0, ble::clients()};
  put16(f + 1, ds_.cmdL);
  put16(f + 3, ds_.cmdR);
  put16(f + 8, up > 0xFFFF ? 0xFFFF : up);
  ble::send(f, sizeof(f));
}
