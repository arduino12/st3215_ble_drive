#include "ui.h"

#include <Adafruit_GFX.h>
#include <Adafruit_NeoPixel.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>

#include "ble_link.h"
#include "config.h"
#include "drive.h"
#include "protocol.h"

static Adafruit_SSD1306 oled(OLED_W, OLED_H, &Wire, -1);
static Adafruit_NeoPixel leds(RGB_COUNT, PIN_RGB, NEO_GRB + NEO_KHZ800);
static bool oledOk = false;

void uiBegin() {
  leds.begin();
  leds.setBrightness(LED_BRIGHTNESS);
  leds.clear();
  leds.show();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (oledOk) {
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.display();
  }
}

// Fault red, advertising blue, connected green, driving cyan,
// connected with a motor missing yellow.
static void ledLoop() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (now - lastMs < 50) return;
  lastMs = now;
  const DriveStatus &s = drive.status();
  uint32_t c;
  if (s.fault) c = leds.Color(255, 0, 0);
  else if (!ble::connected()) c = (now / 500) % 2 ? leds.Color(0, 0, 255) : 0;
  else if (!drive.left().present || !drive.right().present) c = leds.Color(255, 160, 0);
  else if (s.cmdL || s.cmdR) c = leds.Color(0, 255, 255);
  else c = leds.Color(0, 255, 0);
  leds.fill(c);
  leds.show();
}

static void wheelLine(char side, const Wheel &w, int cmd) {
  oled.printf("%c ID%-3d", side, w.id);
  if (w.present) oled.printf("%4.1fV %2dC %+5d", w.st.voltage, w.st.temp, cmd / 10);
  else oled.print(" missing");
  oled.println();
}

static void displayLoop() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (!oledOk || now - lastMs < 200) return;
  lastMs = now;
  const DriveStatus &s = drive.status();

  oled.clearDisplay();
  oled.setCursor(0, 0);
  oled.println(ble::deviceName());
  if (ble::connected()) oled.printf("BLE connected (%u)", ble::clients());
  else oled.print("BLE advertising");
  oled.println();
  wheelLine('L', drive.left(), s.cmdL);
  wheelLine('R', drive.right(), s.cmdR);
  if (s.fault) {
    oled.fillRect(0, 0, OLED_W, 8, SSD1306_BLACK);
    oled.setCursor(0, 0);
    oled.printf("FAULT %s %s", s.fault == FAULT_OVERHEAT ? "hot" : "lost", s.faultSide ? "R" : "L");
  }
  oled.display();
}

void uiLoop() {
  ledLoop();
  displayLoop();
}
