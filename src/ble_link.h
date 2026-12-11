#pragma once
// BLE GATT server: one write characteristic (commands), one notify
// characteristic (telemetry / replies). See PROTOCOL.md.

#include <stddef.h>
#include <stdint.h>

namespace ble {

struct Frame {
  uint8_t len;
  uint8_t d[20];
};

void begin();
void poll();                       // call from loop(): restarts advertising

const char *deviceName();
uint8_t clients();                 // connected centrals
bool connected();

// Latest DRIVE frame (written from the BLE task). atMs = 0: none yet.
void lastDrive(int16_t &left, int16_t &right, uint32_t &atMs);
// Other commands, in arrival order.
bool popCommand(Frame &f);

void send(const uint8_t *data, size_t len);   // notify all subscribers

}  // namespace ble
