"""Reset the board over RTS and print its serial output for a few seconds.

usage: python tools/serial_log.py COM6 [seconds] [command ...]
Commands (e.g. "scan", "status") are sent to the serial console after boot.
"""
import sys
import time

import serial

port = sys.argv[1]
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 4
cmds = sys.argv[3:]

s = serial.Serial(port, 115200, timeout=0.1)
s.dtr = False
s.rts = True          # EN low
time.sleep(0.1)
s.rts = False
s.dtr = False         # re-write DTR so Windows applies RTS (pyserial quirk)
end = time.time() + secs
sent = False
while time.time() < end:
    data = s.read(4096)
    if data:
        sys.stdout.write(data.decode("utf-8", "replace"))
        sys.stdout.flush()
    if cmds and not sent and time.time() > end - secs + 2.5:
        for c in cmds:
            s.write((c + "\n").encode())
            time.sleep(0.8)
        sent = True
s.close()
