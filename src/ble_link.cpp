#include "ble_link.h"

#include <Arduino.h>
#include <NimBLEDevice.h>

#include "config.h"
#include "protocol.h"

namespace ble {

static char s_name[24];
static NimBLEServer *s_server;
static NimBLECharacteristic *s_tx;
static QueueHandle_t s_cmdQueue;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int16_t s_left = 0, s_right = 0;
static volatile uint32_t s_driveMs = 0;
static volatile uint8_t s_clients = 0;

static void setDrive(int16_t l, int16_t r) {
  portENTER_CRITICAL(&s_mux);
  s_left = l;
  s_right = r;
  s_driveMs = millis() | 1;   // never 0 ("no command yet")
  portEXIT_CRITICAL(&s_mux);
}

class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *srv, NimBLEConnInfo &info) override {
    s_clients = srv->getConnectedCount();
    // 15-30 ms connection interval for a snappy joystick, 4 s supervision timeout.
    srv->updateConnParams(info.getConnHandle(), 12, 24, 0, 400);
    // Chrome never starts an MTU exchange; ask from this side.
    ble_gattc_exchange_mtu(info.getConnHandle(), nullptr, nullptr);
    Serial.printf("[ble] connected %s (%u link%s)\n", info.getAddress().toString().c_str(),
                  s_clients, s_clients == 1 ? "" : "s");
  }
  void onDisconnect(NimBLEServer *srv, NimBLEConnInfo &, int reason) override {
    // The count still includes the link that is going away.
    uint8_t n = srv->getConnectedCount();
    s_clients = n ? n - 1 : 0;
    if (!s_clients) setDrive(0, 0);
    Serial.printf("[ble] disconnected (reason 0x%x)\n", reason);
    // Advertising is restarted by poll().
  }
  void onMTUChange(uint16_t mtu, NimBLEConnInfo &) override { Serial.printf("[ble] MTU %u\n", mtu); }
};

class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue();
    const uint8_t *d = v.data();
    size_t n = v.size();
    if (!n) return;
    if (d[0] == OP_DRIVE) {
      if (n >= 5) setDrive((int16_t)(d[1] | (d[2] << 8)), (int16_t)(d[3] | (d[4] << 8)));
      return;
    }
    if (d[0] == OP_STOP) setDrive(0, 0);   // takes effect at the next tick, queue or not
    Frame f;
    f.len = n > sizeof(f.d) ? sizeof(f.d) : n;
    memcpy(f.d, d, f.len);
    if (xQueueSend(s_cmdQueue, &f, 0) != pdTRUE) Serial.println("[ble] command queue full");
  }
};

static ServerCb s_serverCb;
static RxCb s_rxCb;

void begin() {
  s_cmdQueue = xQueueCreate(16, sizeof(Frame));

  const uint64_t mac = ESP.getEfuseMac();   // byte 0 of the MAC is the LSB here
  snprintf(s_name, sizeof(s_name), BLE_NAME_PREFIX "%02X%02X",
           (unsigned)((mac >> 32) & 0xFF), (unsigned)((mac >> 40) & 0xFF));

  NimBLEDevice::init(s_name);
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(247);
  s_server = NimBLEDevice::createServer();
  s_server->setCallbacks(&s_serverCb, false);

  NimBLEService *svc = s_server->createService(BLE_SVC_UUID);
  NimBLECharacteristic *rx = svc->createCharacteristic(
      BLE_RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  rx->setCallbacks(&s_rxCb);
  s_tx = svc->createCharacteristic(BLE_TX_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);

  // Name in the advertisement, 128-bit service UUID in the scan response:
  // both don't fit in 31 bytes together.
  NimBLEAdvertisementData adv, scan;
  adv.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  adv.setName(s_name);
  scan.setCompleteServices(NimBLEUUID(BLE_SVC_UUID));
  NimBLEAdvertising *a = NimBLEDevice::getAdvertising();
  a->setAdvertisementData(adv);
  a->setScanResponseData(scan);
  a->setMinInterval(160);   // 100 ms
  a->setMaxInterval(320);   // 200 ms
  a->start();
  Serial.printf("[ble] advertising as \"%s\" (%s)\n", s_name, NimBLEDevice::getAddress().toString().c_str());
}

// NimBLE-Arduino 2.x does not restart advertising after a disconnect by
// itself. Keep advertising while a link slot is free, so a page refresh that
// leaves a dying link behind can't lock the next connection out.
void poll() {
  static uint32_t last = 0;
  if (millis() - last < 250) return;
  last = millis();
  s_clients = s_server->getConnectedCount();
  NimBLEAdvertising *a = NimBLEDevice::getAdvertising();
  if (!a->isAdvertising() && s_server->getConnectedCount() < CONFIG_BT_NIMBLE_MAX_CONNECTIONS) a->start();
}

const char *deviceName() { return s_name; }
uint8_t clients() { return s_clients; }
bool connected() { return s_clients > 0; }

void lastDrive(int16_t &left, int16_t &right, uint32_t &atMs) {
  portENTER_CRITICAL(&s_mux);
  left = s_left;
  right = s_right;
  atMs = s_driveMs;
  portEXIT_CRITICAL(&s_mux);
}

bool popCommand(Frame &f) { return xQueueReceive(s_cmdQueue, &f, 0) == pdTRUE; }

void send(const uint8_t *data, size_t len) {
  if (!s_clients) return;
  // notify() without a value only marks the characteristic as changed and
  // reads it later, so back-to-back frames collapsed into the last one.
  // With a value, each frame is copied into its own buffer right away.
  s_tx->setValue(data, len);
  s_tx->notify(data, len);
}

}  // namespace ble
