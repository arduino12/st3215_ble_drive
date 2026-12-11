#include "st3215.h"
#include <driver/gpio.h>

#define CMD_PING       0x01
#define CMD_READ       0x02
#define CMD_WRITE      0x03
#define CMD_SYNC_WRITE 0x83

#define DEFAULT_TIMEOUT_US 4000

void ST3215::begin(HardwareSerial &uart, int rxPin, int txPin, uint32_t baud) {
  uart_ = &uart;
  uart_->setRxBufferSize(512);
  uart_->begin(baud, SERIAL_8N1, rxPin, txPin);
  gpio_pullup_en((gpio_num_t)rxPin);
  while (uart_->available()) uart_->read();
}

void ST3215::sendPacket(uint8_t id, uint8_t cmd, const uint8_t *params, uint8_t plen) {
  uint8_t *p = buf_;
  p[0] = 0xFF;
  p[1] = 0xFF;
  p[2] = id;
  p[3] = plen + 2;
  p[4] = cmd;
  uint8_t sum = id + p[3] + cmd;
  for (uint8_t i = 0; i < plen; i++) {
    p[5 + i] = params[i];
    sum += params[i];
  }
  p[5 + plen] = ~sum;
  while (uart_->available()) uart_->read();  // drop stale bytes
  uart_->write(p, plen + 6);
  uart_->flush();
}

int ST3215::readByte(uint32_t deadlineUs) {
  while (!uart_->available()) {
    if ((int32_t)(micros() - deadlineUs) > 0) return -1;
  }
  if (rxCount_ < 255) rxCount_++;
  return uart_->read();
}

// Reply: FF FF id len status [data...] chk ; rlen = number of data bytes.
// Sets lastErr_ to why it failed.
bool ST3215::readPacket(uint8_t id, uint8_t *resp, uint8_t rlen, uint32_t timeoutUs) {
  uint32_t deadline = micros() + timeoutUs;
  int prev = -1, c;
  rxCount_ = 0;
  lastErr_ = ST_RX_TIMEOUT;
  // Sync on FF FF
  while (true) {
    c = readByte(deadline);
    if (c < 0) return false;
    if (prev == 0xFF && c == 0xFF) break;
    prev = c;
  }
  int rid = readByte(deadline);
  if (rid == 0xFF) rid = readByte(deadline);  // tolerate a third FF
  int len = readByte(deadline);
  if (rid < 0 || len < 0) return false;
  if (rid != id || len != rlen + 2) {
    lastErr_ = ST_RX_MISMATCH;
    return false;
  }
  uint8_t sum = rid + len;
  int status = readByte(deadline);
  if (status < 0) return false;
  sum += status;
  for (uint8_t i = 0; i < rlen; i++) {
    c = readByte(deadline);
    if (c < 0) return false;
    if (resp) resp[i] = c;
    sum += c;
  }
  c = readByte(deadline);
  if (c < 0) return false;
  if ((uint8_t)~sum != (uint8_t)c) {
    lastErr_ = ST_RX_CHECKSUM;
    return false;
  }
  lastErr_ = ST_RX_OK;
  return true;
}

bool ST3215::transact(uint8_t id, uint8_t cmd, const uint8_t *params, uint8_t plen,
                      uint8_t *resp, uint8_t rlen, uint32_t timeoutUs) {
  sendPacket(id, cmd, params, plen);
  if (id == ST_BROADCAST_ID) return true;
  return readPacket(id, resp, rlen, timeoutUs);
}

bool ST3215::ping(uint8_t id, uint32_t timeoutUs) {
  return transact(id, CMD_PING, nullptr, 0, nullptr, 0, timeoutUs);
}

bool ST3215::read(uint8_t id, uint8_t addr, uint8_t len, uint8_t *out) {
  uint8_t p[2] = {addr, len};
  bool ok = transact(id, CMD_READ, p, 2, out, len, DEFAULT_TIMEOUT_US);
  switch (lastErr_) {
    case ST_RX_OK:       stats_.ok++; break;
    case ST_RX_TIMEOUT:  stats_.timeout++; break;
    case ST_RX_MISMATCH: stats_.mismatch++; break;
    case ST_RX_CHECKSUM: stats_.checksum++; break;
    default: break;
  }
  return ok;
}

bool ST3215::write(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len) {
  uint8_t p[16];
  if (len > sizeof(p) - 1) return false;
  p[0] = addr;
  memcpy(p + 1, data, len);
  return transact(id, CMD_WRITE, p, len + 1, nullptr, 0, DEFAULT_TIMEOUT_US);
}

bool ST3215::write16(uint8_t id, uint8_t addr, uint16_t v) {
  uint8_t d[2] = {(uint8_t)(v & 0xFF), (uint8_t)(v >> 8)};
  return write(id, addr, d, 2);
}

void ST3215::syncWrite(uint8_t addr, uint8_t dataLen, const uint8_t *ids, uint8_t n,
                       const uint8_t *data) {
  uint8_t p[64];
  uint8_t plen = 2 + n * (dataLen + 1);
  if (plen > sizeof(p)) return;
  p[0] = addr;
  p[1] = dataLen;
  uint8_t *q = p + 2;
  for (uint8_t i = 0; i < n; i++) {
    *q++ = ids[i];
    memcpy(q, data + i * dataLen, dataLen);
    q += dataLen;
  }
  sendPacket(ST_BROADCAST_ID, CMD_SYNC_WRITE, p, plen);
}

bool ST3215::readPosition(uint8_t id, int &pos) {
  uint8_t d[2];
  if (!read(id, ST_REG_CURRENT_POSITION, 2, d)) return false;
  pos = fromSign16(d[0] | (d[1] << 8));
  return true;
}

bool ST3215::readState(uint8_t id, ST3215State &s) {
  uint8_t d[15];
  if (!read(id, ST_REG_CURRENT_POSITION, sizeof(d), d)) return false;
  auto u16 = [&](uint8_t reg) { return (uint16_t)(d[reg - ST_REG_CURRENT_POSITION] |
                                                  (d[reg - ST_REG_CURRENT_POSITION + 1] << 8)); };
  s.pos = fromSign16(u16(ST_REG_CURRENT_POSITION));
  s.speed = fromSign16(u16(ST_REG_CURRENT_SPEED));
  s.load = fromSignBit(u16(ST_REG_CURRENT_LOAD), 10);
  s.voltage = d[ST_REG_CURRENT_VOLTAGE - ST_REG_CURRENT_POSITION] * 0.1f;
  s.temp = d[ST_REG_CURRENT_TEMP - ST_REG_CURRENT_POSITION];
  s.status = d[ST_REG_STATUS - ST_REG_CURRENT_POSITION];
  s.moving = d[ST_REG_MOVING_STATUS - ST_REG_CURRENT_POSITION] != 0;
  s.currentMa = (int)lroundf(abs(fromSign16(u16(ST_REG_CURRENT_CURRENT))) * 6.5f);
  // The 8-bit checksum lets about 1 in 256 corrupted replies through.
  if (s.temp > 100 || s.voltage < 3.0f || s.voltage > 20.0f) {
    lastErr_ = ST_RX_IMPLAUSIBLE;
    stats_.ok--;
    stats_.implausible++;
    return false;
  }
  return true;
}

int ST3215::readTemperature(uint8_t id) {
  uint8_t d;
  if (!read(id, ST_REG_CURRENT_TEMP, 1, &d)) return -1;
  return d;
}

float ST3215::readVoltage(uint8_t id) {
  uint8_t d;
  if (!read(id, ST_REG_CURRENT_VOLTAGE, 1, &d)) return -1;
  return d * 0.1f;
}

int ST3215::isMoving(uint8_t id) {
  uint8_t d;
  if (!read(id, ST_REG_MOVING_STATUS, 1, &d)) return -1;
  return d ? 1 : 0;
}

bool ST3215::setMode(uint8_t id, uint8_t mode) {
  return write8(id, ST_REG_OPERATION_MODE, mode);
}

bool ST3215::setAngleLimits(uint8_t id, uint16_t minPos, uint16_t maxPos) {
  return write16(id, ST_REG_MIN_ANGLE, minPos) && write16(id, ST_REG_MAX_ANGLE, maxPos);
}

bool ST3215::setSpeed(uint8_t id, int speed) {
  return write16(id, ST_REG_RUNNING_SPEED, toSign16(speed));
}

bool ST3215::setGoal(uint8_t id, int pos, uint16_t speed) {
  uint16_t p = toSign16(pos);
  uint8_t d[6] = {(uint8_t)p, (uint8_t)(p >> 8), 0, 0, (uint8_t)speed, (uint8_t)(speed >> 8)};
  return write(id, ST_REG_TARGET_POSITION, d, 6);
}

void ST3215::syncSpeed(const uint8_t *ids, uint8_t n, const int *speeds) {
  uint8_t d[2 * 8];
  for (uint8_t i = 0; i < n && i < 8; i++) {
    uint16_t v = toSign16(speeds[i]);
    d[2 * i] = v & 0xFF;
    d[2 * i + 1] = v >> 8;
  }
  syncWrite(ST_REG_RUNNING_SPEED, 2, ids, n, d);
}

void ST3215::syncGoal(const uint8_t *ids, uint8_t n, const int *pos, uint16_t speed) {
  uint8_t d[6 * 8];
  for (uint8_t i = 0; i < n && i < 8; i++) {
    uint16_t p = toSign16(pos[i]);
    uint8_t *q = d + 6 * i;
    q[0] = p & 0xFF; q[1] = p >> 8;
    q[2] = 0;        q[3] = 0;
    q[4] = speed & 0xFF; q[5] = speed >> 8;
  }
  syncWrite(ST_REG_TARGET_POSITION, 6, ids, n, d);
}

const char *ST3215::changeId(uint8_t oldId, uint8_t newId) {
  if (oldId == newId) return nullptr;
  if (!ping(oldId, 5000)) return "motor not responding";
  if (ping(newId, 5000)) return "new ID already in use";
  if (!write8(oldId, ST_REG_WRITE_LOCK, 0)) return "EEPROM unlock failed";
  // The reply to the ID write comes back from the new ID (or not at all).
  uint8_t p[2] = {ST_REG_ID, newId};
  sendPacket(oldId, CMD_WRITE, p, 2);
  delay(50);
  while (uart_->available()) uart_->read();
  if (!write8(newId, ST_REG_WRITE_LOCK, 1)) return "EEPROM lock failed (check new ID)";
  if (!ping(newId, 5000)) return "verify failed";
  return nullptr;
}
