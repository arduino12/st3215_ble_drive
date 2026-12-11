# BLE protocol

GATT service `7e3a0001-5d2f-4c11-9a3b-32150d1e0001`, advertised as **`ST3215 Drive XXXX`**
(XXXX = last two bytes of the ESP32 MAC). The name is in the advertisement, the 128-bit service UUID in the scan response.

| characteristic | UUID | properties | direction |
|---|---|---|---|
| RX | `7e3a0002-5d2f-4c11-9a3b-32150d1e0001` | write, write without response | browser → robot |
| TX | `7e3a0003-5d2f-4c11-9a3b-32150d1e0001` | read, notify | robot → browser |

Every frame starts with an opcode byte. Multi-byte fields are little-endian. All frames are ≤ 20 bytes, so they fit the
default ATT MTU (the firmware asks for 247 anyway). Sources of truth: `src/protocol.h` (firmware) and `docs/index.html` (page).

## Browser → robot (RX)

| op | name | payload | notes |
|---|---|---|---|
| `01` | DRIVE | `i16 left, i16 right` | −1000…1000 = per mille of *max speed*. Positive = that wheel drives forward (after the reverse settings). Write without response, resend at least every *timeout* ms (the page: every 50 ms while moving). |
| `02` | STOP | – | both wheels to 0 at once |
| `03` | SCAN | – | pings IDs 0–253 (~0.5 s, wheels stop) → one MOTOR per motor found, then SCAN_DONE |
| `04` | SET_ID | `u8 old, u8 new` | writes the ID to the motor's EEPROM → RESULT |
| `05` | SET_ROLES | `u8 leftId, u8 rightId` | stored in the ESP32 (NVS) → CFG, RESULT |
| `06` | SET_CFG | `u16 maxSpeed, u8 acc, u8 flags, u16 timeoutMs, u8 tempLimit` | flags b0 = reverse left, b1 = reverse right. Stored in NVS → CFG, RESULT |
| `07` | GET_CFG | – | → CFG |
| `08` | TORQUE | `u8 on` | 0 = both wheels free (push by hand). Any non-zero DRIVE turns torque back on. |
| `09` | WIGGLE | `u8 id` | spins that motor back and forth twice (~1 s) to show which one it is → RESULT |

Ranges (SET_CFG is refused with RESULT code 6 outside them): maxSpeed 50–4000 steps/s, acc 0–254 (×100 steps/s²,
0 = no ramp), timeoutMs 150–5000, tempLimit 40–90 °C.

## Robot → browser (TX notify)

| op | name | layout (bytes after the opcode) |
|---|---|---|
| `81` | TELEM (10 Hz, one per wheel) | `u8 side` (0 L, 1 R), `u8 flags` (b0 present, b1 torque on, b2 over temp limit now), `u8 id`, `u8 volt×10`, `u8 temp °C`, `i16 speed` steps/s (+ = forward), `i16 load` 0.1 %, `u16 current mA`, `u8 status` (servo error bits), `u16 position` 0–4095, `u16 read errors` |
| `82` | STATE (10 Hz) | `i16 cmdL, i16 cmdR` (applied command, per mille), `u8 flags` (b0 stale: no fresh DRIVE, b1 fault latched, b2 busy), `u8 fault` (0 none, 1 overheat, 2 motor lost while driving), `u8 faultSide`, `u16 uptime s`, `u8 connected clients` |
| `83` | SCAN_DONE | `u8 found`, `u8 nGarbled`, `u8 garbledIds[nGarbled]` (≤ 16) |
| `84` | MOTOR | `u8 id, u8 volt×10, u8 temp, u8 mode` (0 position, 1 velocity, 2 PWM, 3 step), `u8 torque, u8 fwMajor, u8 fwMinor, u16 position, u8 status` |
| `85` | CFG | `u8 leftId, u8 rightId, u16 maxSpeed, u8 acc, u8 flags, u16 timeoutMs, u8 tempLimit, u8 fw major, minor, patch` |
| `86` | RESULT | `u8 op, u8 code, u8 a, u8 b` |

Servo status bits: `01` voltage, `02` sensor, `04` temperature, `08` current, `10` angle, `20` overload.

RESULT codes: 0 OK, 1 motor not responding, 2 new ID already in use, 3 EEPROM unlock failed, 4 EEPROM lock failed,
5 verify failed, 6 invalid values, 7 two motors answer on this ID.

## Safety behaviour (firmware)

- **Watchdog:** no DRIVE frame for *timeout* ms, or no BLE client → both wheels 0.
- **Faults latch** and hold the wheels at 0 until the cause is gone **and** the command returns to 0
  (the robot never drives off by itself when a fault clears):
  - overheat: a motor ≥ *tempLimit* for 1 s of consecutive readings (a single corrupted reply can't trigger it);
    clears 5 °C below the limit;
  - motor lost: 5 failed reads in a row while driving.
- Replies with impossible values (temp > 100 °C, voltage outside 3–20 V) are rejected (the STS checksum is only 8 bits).
- A missing motor is retried every second, but only while the command is 0.
- SET_ID refuses when two motors answer on the old ID: both would take the new ID.

## Verified on hardware (2026-12-11, `tools/ble_test.py` from a Windows PC)

CFG, TELEM, STATE, SCAN (one motor, ID 1, 11.7 V), WIGGLE, DRIVE 150‰ → measured 350 steps/s (command 360; the servo
reports speed in steps of 50), watchdog stop after the frames stop. MTU 247 negotiated.
Not yet verified with two motors at once, SET_ID, or from Chrome.
