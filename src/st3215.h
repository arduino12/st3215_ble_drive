#pragma once
// ST3215 (Feetech STS protocol) bus servo driver.
// From coil_wrap_machine_v1 (ported from the st3215-rods MicroPython driver).
// The Waveshare board has a half-duplex buffer with separate RX/TX pins and no
// TX echo.

#include <Arduino.h>

#define ST_BROADCAST_ID 254
#define ST_MAX_ID       253

enum : uint8_t {
  ST_REG_FW_MAJOR        = 0x00,   // 0x00-0x04: firmware / servo version
  ST_REG_ID              = 0x05,
  ST_REG_MIN_ANGLE       = 0x09,
  ST_REG_MAX_ANGLE       = 0x0B,
  ST_REG_OPERATION_MODE  = 0x21,
  ST_REG_TORQUE_SWITCH   = 0x28,
  ST_REG_ACCELERATION    = 0x29,
  ST_REG_TARGET_POSITION = 0x2A,
  ST_REG_RUNNING_TIME    = 0x2C,
  ST_REG_RUNNING_SPEED   = 0x2E,
  ST_REG_WRITE_LOCK      = 0x37,
  ST_REG_CURRENT_POSITION= 0x38,   // 0x38-0x46: live state block
  ST_REG_CURRENT_SPEED   = 0x3A,
  ST_REG_CURRENT_LOAD    = 0x3C,
  ST_REG_CURRENT_VOLTAGE = 0x3E,
  ST_REG_CURRENT_TEMP    = 0x3F,
  ST_REG_STATUS          = 0x41,
  ST_REG_MOVING_STATUS   = 0x42,
  ST_REG_CURRENT_CURRENT = 0x45,
};

enum : uint8_t {
  ST_MODE_POSITION = 0,
  ST_MODE_VELOCITY = 1,
  ST_MODE_PWM      = 2,
  ST_MODE_STEP     = 3,
};

// Status register (0x41) bits: protection that tripped.
enum : uint8_t {
  ST_ERR_VOLTAGE  = 0x01,
  ST_ERR_SENSOR   = 0x02,
  ST_ERR_TEMP     = 0x04,
  ST_ERR_CURRENT  = 0x08,
  ST_ERR_ANGLE    = 0x10,
  ST_ERR_OVERLOAD = 0x20,
};

// One read of registers 0x38..0x46.
struct ST3215State {
  int pos = 0;          // 0..4095
  int speed = 0;        // steps/s, signed
  int load = 0;         // 0.1 %, signed
  float voltage = 0;    // V
  int temp = 0;         // deg C
  uint8_t status = 0;   // ST_ERR_* bits
  bool moving = false;
  int currentMa = 0;
};

// Why the last reply wait failed.
enum STRxError : uint8_t {
  ST_RX_OK,
  ST_RX_TIMEOUT,      // no reply, or cut short
  ST_RX_MISMATCH,     // wrong ID or length
  ST_RX_CHECKSUM,
  ST_RX_IMPLAUSIBLE,  // checksum OK but the values can't be right
};

// Counts over every read() (pings and writes are not counted).
struct ST3215Stats {
  uint32_t ok = 0, timeout = 0, mismatch = 0, checksum = 0, implausible = 0;
};

class ST3215 {
 public:
  void begin(HardwareSerial &uart, int rxPin, int txPin, uint32_t baud);

  bool ping(uint8_t id, uint32_t timeoutUs = 2000);
  bool read(uint8_t id, uint8_t addr, uint8_t len, uint8_t *out);
  bool write(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len);
  bool write8(uint8_t id, uint8_t addr, uint8_t v) { return write(id, addr, &v, 1); }
  bool write16(uint8_t id, uint8_t addr, uint16_t v);
  // SYNC WRITE: same register block to several servos, no reply.
  void syncWrite(uint8_t addr, uint8_t dataLen, const uint8_t *ids, uint8_t n,
                 const uint8_t *data);

  bool readPosition(uint8_t id, int &pos);
  // false on a bus error, or on values no servo can report (corrupted reply).
  bool readState(uint8_t id, ST3215State &s);
  // Returns -1 on bus error.
  int readTemperature(uint8_t id);
  float readVoltage(uint8_t id);
  int isMoving(uint8_t id);

  bool setMode(uint8_t id, uint8_t mode);
  bool setTorque(uint8_t id, bool on) { return write8(id, ST_REG_TORQUE_SWITCH, on ? 1 : 0); }
  bool setAcceleration(uint8_t id, uint8_t acc) { return write8(id, ST_REG_ACCELERATION, acc); }
  bool setAngleLimits(uint8_t id, uint16_t minPos, uint16_t maxPos);
  bool setSpeed(uint8_t id, int speed);                 // velocity mode, steps/s, signed
  bool setGoal(uint8_t id, int pos, uint16_t speed);    // position mode

  void syncSpeed(const uint8_t *ids, uint8_t n, const int *speeds);
  void syncGoal(const uint8_t *ids, uint8_t n, const int *pos, uint16_t speed);

  // Returns nullptr on success, otherwise an error message.
  const char *changeId(uint8_t oldId, uint8_t newId);

  // Bytes received during the last reply wait. A failed ping that still got
  // bytes means a garbled reply, usually two motors sharing one ID.
  uint8_t lastRxBytes() const { return rxCount_; }
  STRxError lastError() const { return lastErr_; }
  const ST3215Stats &stats() const { return stats_; }
  // For checks above this layer (e.g. a position jump the motor can't make).
  void countImplausible() { stats_.implausible++; }

  static uint16_t toSign16(int v) { return v < 0 ? (uint16_t)((-v) | 0x8000) : (uint16_t)v; }
  static int fromSign16(uint16_t v) { return (v & 0x8000) ? -(int)(v & 0x7FFF) : (int)v; }
  static int fromSignBit(uint16_t v, uint8_t bit) {
    uint16_t m = 1u << bit;
    return (v & m) ? -(int)(v & (m - 1)) : (int)(v & (m - 1));
  }

 private:
  bool transact(uint8_t id, uint8_t cmd, const uint8_t *params, uint8_t plen,
                uint8_t *resp, uint8_t rlen, uint32_t timeoutUs);
  void sendPacket(uint8_t id, uint8_t cmd, const uint8_t *params, uint8_t plen);
  bool readPacket(uint8_t id, uint8_t *resp, uint8_t rlen, uint32_t timeoutUs);
  int readByte(uint32_t deadlineUs);

  HardwareSerial *uart_ = nullptr;
  uint8_t buf_[160];
  uint8_t rxCount_ = 0;
  STRxError lastErr_ = ST_RX_OK;
  ST3215Stats stats_;
};
