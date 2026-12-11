# ST3215 BLE Drive

Two-wheel robot on two **ST3215** bus servos (velocity mode), driven from the browser over **Bluetooth LE**.
No app, no WiFi: the page talks to the ESP32 directly through Web Bluetooth.

**Live page:** https://arduino12.github.io/st3215_ble_drive/ (demo without hardware: [`?sim`](https://arduino12.github.io/st3215_ble_drive/?sim))

- Drive with a joystick, tank sliders, `W A S D` / arrow keys or a gamepad, with a speed limit
- Live telemetry per wheel: voltage, temperature, speed (rpm, m/s), load, current, position, servo error bits
- Read the motor IDs (bus scan), write a new ID to a motor, choose which ID is the left / right wheel
- Settings stored in the ESP32: max speed, acceleration, reverse per side, command timeout, temperature limit

## Hardware

Waveshare **Servo Driver with ESP32** (ESP32-WROOM-32, CP210x, 0.91" OLED, 2 RGB LEDs). Same board as
st3215-snake-path. Servo bus on GPIO 18/19 at 1 Mbaud. **The motors are powered from the DC jack**: USB alone
powers only the ESP32, and a scan then finds no motor.

| LED | meaning |
|---|---|
| blinking blue | waiting for a connection |
| green | connected, both motors present |
| yellow | connected, a motor is missing |
| cyan | driving |
| red | fault (overheat / motor lost) |

The OLED shows the BLE name, both wheels (ID, V, °C, command) and faults.

## Use

1. Open the page in **Chrome or Edge** (Windows, macOS, Android). Firefox and Safari have no Web Bluetooth;
   on iPhone use the Bluefy browser.
2. **Connect** → pick `ST3215 Drive XXXX`.
3. Drive. Everything stops if you release the controls, switch tabs, the page loses focus,
   or the link drops (the robot stops by itself after the command timeout, 500 ms by default).

### Setting the motor IDs

New ST3215s all come as **ID 1**, and two motors on one ID garble each other. The robot uses
**left = ID 1, right = ID 2** by default:

1. Connect **only the right motor**, press **Scan bus**, type **2** in its "new ID" box, press **Write**.
2. Connect the left motor too and scan again: ID 1 and ID 2.
3. **Wiggle** shows which motor is which. Swap them with **→ L / → R** if needed.
4. If the robot drives backwards or spins on "forward", flip **Reverse left / Reverse right** in Settings.

## Firmware

PlatformIO, Arduino (espressif32@6.13.0, core 2.0.17), NimBLE-Arduino 2.x. Run from PowerShell:

```
pio run -t upload        # upload_port in platformio.ini (COM6 on the bench PC)
pio device monitor
```

Serial console (115200): `scan`, `id <old> <new>`, `roles <left> <right>`, `wiggle <id>`, `torque 0|1`, `status`.

## Files

| file | |
|---|---|
| `docs/index.html` | the page (single file, served by GitHub Pages from `docs/`) |
| `PROTOCOL.md` | BLE service, frames, safety behaviour |
| `src/drive.cpp` | control loop: watchdog, faults, telemetry, scan, ID write, wiggle |
| `src/ble_link.cpp` | NimBLE GATT server |
| `src/st3215.cpp` | ST3215 (Feetech STS) bus driver, from st3215-snake-path |
| `tools/ble_test.py` | protocol bench test from the PC (bleak): `python tools/ble_test.py --drive 150` |
| `tools/serial_log.py` | reset the board and print the serial log, optionally send console commands |
