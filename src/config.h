#pragma once
// st3215_ble_drive - board pins and tuning.

#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 0
#define FW_VERSION_PATCH 0
#define FW_VERSION       "1.0.0"

// Waveshare Servo Driver with ESP32 (same map as st3215-snake-path).
#define PIN_SERVO_RX   18
#define PIN_SERVO_TX   19
#define SERVO_BAUD     1000000

#define PIN_I2C_SDA    21
#define PIN_I2C_SCL    22
#define OLED_ADDR      0x3C
#define OLED_W         128
#define OLED_H         32

#define PIN_RGB        23
#define RGB_COUNT      2
#define LED_BRIGHTNESS 40

// BLE: "ST3215 Drive XXXX" (last two MAC bytes). The page filters on the
// prefix and the service UUID. See PROTOCOL.md.
#define BLE_NAME_PREFIX "ST3215 Drive "
#define BLE_SVC_UUID    "7e3a0001-5d2f-4c11-9a3b-32150d1e0001"
#define BLE_RX_UUID     "7e3a0002-5d2f-4c11-9a3b-32150d1e0001"  // write: browser -> robot
#define BLE_TX_UUID     "7e3a0003-5d2f-4c11-9a3b-32150d1e0001"  // notify: robot -> browser

// Control loop
#define CTRL_PERIOD_MS   20     // 50 Hz: speed command + state read of both motors
#define TELEM_PERIOD_MS  100    // 10 Hz telemetry to the browser
#define FAIL_LIMIT       5      // consecutive failed reads before a motor counts as missing
#define HOTPLUG_MS       1000   // retry a missing motor this often
#define SCAN_PING_US     1500
#define TEMP_FAULT_MS    1000   // over-temperature must last this long (one bad read is not a fault)
#define TEMP_HYST        5      // the fault clears this far below the limit
#define STEPS_PER_REV    4096
#define WIGGLE_SPEED     500    // steps/s, "identify" wiggle
#define WIGGLE_MS        250
