#pragma once
// Binary frames on the BLE link. Every frame is <= 20 bytes so it fits the
// default ATT MTU (23) as well. Multi-byte fields are little-endian.
// Full description: PROTOCOL.md (keep both in sync with docs/index.html).

#include <stdint.h>

// Browser -> robot (RX characteristic)
enum : uint8_t {
  OP_DRIVE     = 0x01,  // i16 left, i16 right: -1000..1000 (per mille of max speed). Resend < timeout.
  OP_STOP      = 0x02,  //
  OP_SCAN      = 0x03,  // scan the bus, IDs 0..253 -> MOTOR frames, then SCAN_DONE
  OP_SET_ID    = 0x04,  // u8 old, u8 new (written to the servo's EEPROM)
  OP_SET_ROLES = 0x05,  // u8 leftId, u8 rightId
  OP_SET_CFG   = 0x06,  // u16 maxSpeed, u8 acc, u8 flags(b0 invL, b1 invR), u16 timeoutMs, u8 tempLimit
  OP_GET_CFG   = 0x07,  //
  OP_TORQUE    = 0x08,  // u8 on (0 = both wheels free)
  OP_WIGGLE    = 0x09,  // u8 id: short back-and-forth to find which motor it is
};

// Robot -> browser (TX characteristic, notify)
enum : uint8_t {
  EV_TELEM     = 0x81,  // one per wheel, 10 Hz
  EV_STATE     = 0x82,  // 10 Hz
  EV_SCAN_DONE = 0x83,
  EV_MOTOR     = 0x84,  // one per motor found by a scan
  EV_CFG       = 0x85,
  EV_RESULT    = 0x86,  // u8 op, u8 code, u8 a, u8 b
};

// EV_RESULT codes
enum : uint8_t {
  RES_OK = 0,
  RES_NO_REPLY,       // motor not responding
  RES_ID_IN_USE,      // new ID already answers
  RES_UNLOCK_FAILED,
  RES_LOCK_FAILED,
  RES_VERIFY_FAILED,
  RES_BAD_ARGS,
  RES_GARBLED,        // two motors answer on this ID
};

// EV_STATE fault codes
enum : uint8_t {
  FAULT_NONE = 0,
  FAULT_OVERHEAT,     // a motor stayed over the temperature limit
  FAULT_LOST,         // a motor stopped answering while driving
};

// EV_TELEM flags
enum : uint8_t {
  TF_PRESENT = 0x01,
  TF_TORQUE  = 0x02,
  TF_HOT     = 0x04,  // over the limit right now (fault after TEMP_FAULT_MS)
};

// EV_STATE flags
enum : uint8_t {
  SF_STALE  = 0x01,   // no fresh drive command: wheels stopped by the watchdog
  SF_FAULT  = 0x02,   // latched until the command returns to 0 and the cause is gone
  SF_BUSY   = 0x04,   // scan / ID write in progress
};
