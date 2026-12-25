#!/usr/bin/env python3
"""Read-only servo check: voltage, temperature, current and alarm bits of every
servo board, the USB port it is plugged into and which motors do not answer.
Servo boards plugged in without a name are listed under "_unnamed" (never opened).
Prints one JSON line. No motion, no torque change.

Same registers and rules as power_check.py in the old code. Runs as its own
short process (the server kills it after a few seconds) because the Feetech
SDK can hang forever on a stuck USB board. Ports that another program has
open are skipped, never shared.

  python3 servo_probe.py [--skip key,key]    all boards except the skipped ones
"""
import glob
import json
import os
import re
import sys
import time

ADDR_VOLT, ADDR_TEMP, ADDR_ERR, ADDR_CURR = 62, 63, 65, 69
BOARDS = [  # key, device link, servo ids
    ("right_follower", "/dev/so101_right_follower", range(1, 7)),
    ("left_follower", "/dev/so101_left_follower", range(1, 7)),
    ("right_leader", "/dev/so101_right_leader", range(1, 7)),
    ("left_leader", "/dev/so101_left_leader", range(1, 7)),
    ("base", "/dev/so101_base", range(7, 11)),
]


def users(dev):
    """PIDs that have this device open (same method as the old power_check.busy)."""
    real = os.path.realpath(dev)
    me = os.getpid()
    out = []
    for fd in glob.glob("/proc/[0-9]*/fd/*"):
        try:
            if os.readlink(fd) == real:
                pid = int(fd.split("/")[2])
                if pid != me:
                    out.append(pid)
        except (OSError, ValueError):
            pass
    return sorted(set(out))


def comm(pid):
    try:
        return open(f"/proc/{pid}/comm").read().strip()
    except OSError:
        return "?"


def port_from_sys(path):
    """'/sys/devices/.../1-2.2.3/1-2.2.3:1.0' -> '2.2.3': where a USB board is plugged in, the same numbers the
    Robot setup page shows ('' when unknown)."""
    m = re.search(r"/\d+-([\d.]+):\d+\.\d+$", path or "")
    return m.group(1) if m else ""


def usb_port(dev):
    tty = os.path.basename(os.path.realpath(dev))
    return port_from_sys(os.path.realpath(f"/sys/class/tty/{tty}/device"))


def unnamed_boards(boards=None, names=None):
    """Servo boards (CH343 chip, 1a86) that are plugged in but no /dev/so101_* name points at: the robot cannot
    use them until they are named on the Robot setup page. Only the USB device list is read, never the board."""
    boards = glob.glob("/dev/serial/by-id/*1a86*") if boards is None else boards
    named = {os.path.realpath(n) for n in (glob.glob("/dev/so101_*") if names is None else names)}
    return [{"usb": usb_port(b)} for b in sorted(boards) if os.path.realpath(b) not in named]


def probe(skip):
    out = {}
    for key, dev, ids in BOARDS:
        if not os.path.exists(dev):
            out[key] = {"state": "missing"}
            continue
        out[key] = {**read_board(key, dev, ids, skip), "usb": usb_port(dev)}
    out["_unnamed"] = unnamed_boards()
    return out


def read_board(key, dev, ids, skip):
    from scservo_sdk import PacketHandler, PortHandler

    if key in skip:
        return {"state": "busy", "by": "job"}
    pids = users(dev)
    if pids:
        return {"state": "busy", "by": comm(pids[0])}
    port, ph = PortHandler(dev), PacketHandler(0)
    try:
        if not port.openPort() or not port.setBaudRate(1_000_000):
            return {"state": "error", "msg": "cannot open port"}
        servos = {}
        for sid in ids:
            _, res, _ = ph.ping(port, sid)
            if res != 0:
                continue
            s = {}
            v, r, _ = ph.read1ByteTxRx(port, sid, ADDR_VOLT)
            if r == 0:
                s["v"] = round(v / 10.0, 1)
            t, r, _ = ph.read1ByteTxRx(port, sid, ADDR_TEMP)
            if r == 0:
                s["t"] = t
            e, r, _ = ph.read1ByteTxRx(port, sid, ADDR_ERR)
            if r == 0:
                s["err"] = e
            c, r, _ = ph.read2ByteTxRx(port, sid, ADDR_CURR)
            if r == 0:
                s["ma"] = round((c & 0x7FFF) * 6.5)
            servos[str(sid)] = s
            time.sleep(0.002)
        volts = [s["v"] for s in servos.values() if "v" in s]
        temps = [s["t"] for s in servos.values() if "t" in s]
        return {"state": "ok" if servos else "silent", "n": len(servos), "of": len(ids), "servos": servos,
                "missing": [i for i in ids if str(i) not in servos],
                "vmin": min(volts, default=None), "tmax": max(temps, default=None),
                "alarm": any(s.get("err") for s in servos.values())}
    except Exception as e:  # noqa: BLE001 - report, never crash the server
        return {"state": "error", "msg": str(e)[:120]}
    finally:
        try:
            port.closePort()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    skip = set()
    if "--skip" in sys.argv:
        skip = set(sys.argv[sys.argv.index("--skip") + 1].split(","))
    print(json.dumps({"t": time.time(), "boards": probe(skip)}))
