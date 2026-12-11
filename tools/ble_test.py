"""Bench test of the BLE protocol from the PC (bleak), without the browser.

usage: python tools/ble_test.py [--drive PERMILLE] [--wiggle ID]
Connects to the first "ST3215 Drive" found, prints config, telemetry and a
bus scan, then optionally drives both wheels at PERMILLE for 1.5 s.
"""
import argparse
import asyncio
import struct
import time

from bleak import BleakClient, BleakScanner

SVC = "7e3a0001-5d2f-4c11-9a3b-32150d1e0001"
RX = "7e3a0002-5d2f-4c11-9a3b-32150d1e0001"
TX = "7e3a0003-5d2f-4c11-9a3b-32150d1e0001"

t0 = time.time()
telem = {}


def on_rx(_, data: bytearray):
    op = data[0]
    ts = f"{time.time() - t0:6.2f}"
    if op == 0x81:
        side, flags, mid, v, temp, spd, load, cur, status, pos, err = struct.unpack("<BBBBBhhHBHH", data[1:17])
        telem[side] = (flags, mid, v / 10, temp, spd, load, cur, status, pos, err)
    elif op == 0x82:
        l, r, flags, fault, fside, up, clients = struct.unpack("<hhBBBHB", data[1:11])
        telem["state"] = (l, r, flags, fault, fside, up, clients)
    elif op == 0x83:
        print(ts, f"SCAN_DONE found={data[1]} garbled={list(data[3:3 + data[2]])}")
    elif op == 0x84:
        mid, v, temp, mode, torque, fwmaj, fwmin, pos, status = struct.unpack("<BBBBBBBHB", data[1:11])
        print(ts, f"MOTOR id={mid} {v / 10:.1f}V {temp}C mode={mode} torque={torque} fw={fwmaj}.{fwmin} pos={pos} st={status:#x}")
    elif op == 0x85:
        l, r, maxs, acc, fl, tmo, lim, a, b, c = struct.unpack("<BBHBBHBBBB", data[1:13])
        print(ts, f"CFG left={l} right={r} max={maxs} acc={acc} inv={fl & 1}/{fl >> 1 & 1} timeout={tmo} limit={lim} fw={a}.{b}.{c}")
    elif op == 0x86:
        print(ts, f"RESULT op={data[1]:#x} code={data[2]} a={data[3]} b={data[4]}")
    else:
        print(ts, "?", data.hex())


def show():
    for side in (0, 1):
        if side in telem:
            f, mid, v, temp, spd, load, cur, st, pos, err = telem[side]
            print(f"   {'LR'[side]} id={mid} present={f & 1} torque={f >> 1 & 1} {v:.1f}V {temp}C "
                  f"speed={spd} load={load} {cur}mA st={st:#x} pos={pos} err={err}")
    if "state" in telem:
        print("   state", telem["state"])


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drive", type=int, default=0)
    ap.add_argument("--wiggle", type=int, default=-1)
    args = ap.parse_args()

    dev = await BleakScanner.find_device_by_filter(lambda d, ad: (d.name or "").startswith("ST3215 Drive"), timeout=10)
    if not dev:
        raise SystemExit("not found")
    print("found", dev.name, dev.address)
    async with BleakClient(dev) as c:
        print("connected, MTU", c.mtu_size)
        await c.start_notify(TX, on_rx)
        await c.write_gatt_char(RX, b"\x07", response=True)
        await asyncio.sleep(1.0)
        show()
        await c.write_gatt_char(RX, b"\x03", response=True)
        await asyncio.sleep(1.5)
        if args.wiggle >= 0:
            await c.write_gatt_char(RX, bytes([0x09, args.wiggle]), response=True)
            await asyncio.sleep(1.5)
        if args.drive:
            end = time.time() + 1.5
            while time.time() < end:
                await c.write_gatt_char(RX, struct.pack("<Bhh", 1, args.drive, args.drive), response=False)
                await asyncio.sleep(0.1)
            show()
            print("   stop by watchdog (no more frames)...")
            await asyncio.sleep(1.0)
            show()
        await c.write_gatt_char(RX, b"\x02", response=True)


asyncio.run(main())
