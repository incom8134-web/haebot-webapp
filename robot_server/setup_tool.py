#!/usr/bin/env python3
"""Robot setup page, hardware side. Runs as its own short process for each command (a stuck USB board
can never hang the server) and prints one line: @SETUP {json}.

Reuses the old code: the device list and the board names come from the old registration program
(so101_device_setup.py: USB devices, udev registry, role states), ID changes from the old servo tester
(so101_servo_tester.Bus.change_id), "who has this port open" from scan_servos.users_of.

  setup_tool.py scan                       boards (motor IDs, shared IDs), cameras, lidar, role states. Read only
  setup_tool.py listen SECONDS             the first motor turned by hand on any free board. Read only
  setup_tool.py setid DEV NEW              only when exactly one motor answers on DEV, with clean reads
  setup_tool.py renumber DEV OLD:NEW,...   several ID changes, each checked first (new ID free, old ID there)
  setup_tool.py jog DEV ID[,ID...]         gentle arm test: each motor +9, -9 degrees, back, torque off
  setup_tool.py snap VIDEO OUT.jpg         one picture from a camera
"""
from __future__ import annotations

import glob
import json
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from robot_server import setup_logic as sl  # noqa: E402

SO101 = Path(os.environ.get("KIRO_SO101_DIR", "~/so101")).expanduser()
sys.path.insert(0, str(SO101))
BAUD = 1_000_000
LIDAR_VID = "10c4"     # CP210x: the RPLIDAR's USB serial chip
ORBBEC_VID = "2bc5"
ADDR_POS, ADDR_TORQUE, ADDR_GOAL, ADDR_ACCEL, ADDR_SPEED, ADDR_TLIMIT, ADDR_MODE = 56, 40, 42, 41, 46, 48, 33


def out(**kw):
    print("@SETUP " + json.dumps(kw), flush=True)


def by_id(dev: str) -> str:
    """The stable /dev/serial/by-id name of a tty (ttyACM numbers change on every plug)."""
    real = os.path.realpath(dev)
    for p in glob.glob("/dev/serial/by-id/*"):
        if os.path.realpath(p) == real:
            return p
    return dev


def users(dev: str) -> list:
    import scan_servos  # old code
    return scan_servos.users_of(dev)


class Port:
    """scservo_sdk without retries: a failed read must count as failed (that is how a shared ID shows)."""

    def __init__(self, dev: str):
        from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler
        self.ok, self.ph, self.pk = COMM_SUCCESS, PortHandler(dev), PacketHandler(0)
        if not self.ph.openPort():
            raise OSError(f"cannot open {dev}")
        self.ph.setBaudRate(BAUD)

    def ping(self, sid: int) -> bool:
        return self.pk.ping(self.ph, sid)[1] == self.ok

    def pos(self, sid: int) -> int | None:
        v, r, _ = self.pk.read2ByteTxRx(self.ph, sid, ADDR_POS)
        return v if r == self.ok else None

    def rd(self, sid: int, addr: int, n: int = 2) -> int:
        v, r, _ = (self.pk.read2ByteTxRx if n == 2 else self.pk.read1ByteTxRx)(self.ph, sid, addr)
        if r != self.ok:
            raise OSError(f"ID {sid}: no answer")
        return v

    def wr(self, sid: int, addr: int, v: int, n: int = 2) -> None:
        for _ in range(3):
            r, _e = (self.pk.write2ByteTxRx if n == 2 else self.pk.write1ByteTxRx)(self.ph, sid, addr, int(v))
            if r == self.ok:
                return
            time.sleep(0.01)
        raise OSError(f"ID {sid}: write {addr} got no answer")

    def close(self) -> None:
        try:
            self.ph.closePort()
        except Exception:  # noqa: BLE001
            pass


def probe(dev: str) -> dict:
    """Motor IDs that answer, and which of them answer badly (several motors on one ID)."""
    p = Port(dev)
    try:
        ids = [s for s in sl.SCAN_IDS if p.ping(s)]
        shared, volt = [], None
        for s in ids:
            good = sum(p.pos(s) is not None for _ in range(10))
            if good < 9:
                shared.append(s)
            elif volt is None:
                try:
                    volt = p.rd(s, 62, 1) / 10
                except OSError:
                    pass
        return {"ids": ids, "shared": shared, "volt": volt}
    finally:
        p.close()


def scan() -> dict:
    import so101_device_setup as ds  # old code: USB devices and the udev registry
    devices = ds.RealBackend().scan()
    sysreg, reg = ds.load_registries()
    reg.resolve_modes(devices)
    roles, owner = {}, {}
    for role in ds.ROLES:
        _text, tag, conn = ds.role_state(role, reg, sysreg, devices)
        e = reg.entries.get(role.key)
        roles[role.key] = {"state": tag, "dev": None if conn == "-" else conn, "registered": bool(e),
                           "since": (e.registered or None) if e else None}   # the day it was named (ISO date)
        if e is not None:
            for _d, n in reg.matches(e, devices):
                owner[os.path.realpath(n.dev)] = role.key
    boards, cams, lidars = [], [], []
    for d in devices:
        if d.ttys:
            n = d.ttys[0]
            row = {"dev": by_id(n.dev), "tty": n.dev, "serial": d.serial, "product": d.title, "port": ds.port_of(n.id_path),
                   "role": owner.get(os.path.realpath(n.dev))}
            if d.vid == LIDAR_VID:
                lidars.append(row)
                continue
            busy = users(n.dev)
            if busy:
                row.update(busy=busy[0][1][:60], ids=[], shared=[], kind="busy", issues=[])
            else:
                try:
                    row.update(probe(n.dev))
                except OSError as e:
                    row.update(ids=[], shared=[], error=str(e)[:80])
                row["kind"] = sl.board_kind(row["ids"], row["shared"])
                row["issues"] = sl.board_issues(row["kind"], row["ids"], row["shared"])
            boards.append(row)
        elif d.cams:
            n = d.color_nodes()[0]
            cams.append({"dev": n.dev, "product": d.title, "port": ds.port_of(n.id_path), "top": d.vid == ORBBEC_VID,
                         "role": owner.get(os.path.realpath(n.dev))})
    return {"boards": boards, "cameras": cams, "lidars": lidars, "roles": roles}


def listen(seconds: float) -> dict:
    """Watch every free board; the first motor turned by hand (15 degrees, then still) wins."""
    ports = {}
    for dev in sorted(glob.glob("/dev/serial/by-id/*")):
        if "Silicon_Labs" in dev or users(dev):
            continue
        try:
            p = Port(dev)
        except OSError:
            continue
        ids = [s for s in sl.SCAN_IDS if p.ping(s)]
        if ids:
            ports[dev] = (p, ids)
        else:
            p.close()
    if not ports:
        return {"ok": False, "msg": "NO_BOARDS"}
    try:
        hist: dict = {}
        still: dict = {}
        end = time.time() + seconds
        while time.time() < end:
            for dev, (p, ids) in ports.items():
                for s in ids:
                    v = p.pos(s)
                    if v is None:
                        continue
                    h = hist.setdefault((dev, s), [])
                    if h and abs((v - h[-1] + 2048) % 4096 - 2048) >= 3:
                        still[(dev, s)] = time.time()
                    h.append(v)
            travels = {k: sl.travel(h) for k, h in hist.items()}
            best = sl.picked(travels)
            if best and time.time() - still.get(best, 0) > 0.6:
                dev, sid = best
                return {"ok": True, "dev": dev, "id": sid, "deg": round(travels[best] * 360 / sl.STEPS_PER_TURN)}
            time.sleep(0.02)
        return {"ok": False, "msg": "NOTHING_MOVED"}
    finally:
        for p, _ in ports.values():
            p.close()


def check_one(p: Port) -> int:
    """The ID of the only motor on the board, or raises: setting an ID with two motors on would give both the same ID."""
    ids = [s for s in range(0, 31) if p.ping(s)]
    if len(ids) != 1:
        raise ValueError("ONE_MOTOR" if ids else "NO_MOTOR")
    if sum(p.pos(ids[0]) is not None for _ in range(20)) < 19:
        raise ValueError("ONE_MOTOR")   # pings pass but reads crash: several motors share that ID
    return ids[0]


def change_ids(dev: str, steps: list[tuple[int, int]]) -> None:
    from so101_servo_tester import Bus  # old code: the lerobot ID-change order
    bus = Bus(dev, BAUD)
    try:
        for old, new in steps:
            if bus.ping(new) is not None or bus.ping(old) is None:
                raise ValueError(f"ID {old}->{new}: new ID taken or old ID missing")
            if bus.change_id(old, new) is None:
                raise OSError(f"ID {new} did not answer after the change")
    finally:
        bus.close()


def jog(dev: str, ids: list[int]) -> list[dict]:
    """Each motor: target = where it is (no jump), half torque, slow; +100, -100 steps, back; torque off.
    The arm ends where it started. A joint resting on its end stop simply does not get there."""
    p, res, touched = Port(dev), [], []
    try:
        for sid in ids:
            if p.rd(sid, ADDR_MODE, 1) != 0:
                res.append({"id": sid, "skip": "mode"})
                continue
            p0 = p.rd(sid, ADDR_POS)
            if not 150 <= p0 <= 3945:
                res.append({"id": sid, "skip": "end"})
                continue
            p.wr(sid, ADDR_GOAL, p0)
            touched.append(sid)
            p.wr(sid, ADDR_TLIMIT, 500)
            p.wr(sid, ADDR_ACCEL, 20, 1)
            p.wr(sid, ADDR_SPEED, 400)
            p.wr(sid, ADDR_TORQUE, 1, 1)
            got = []
            for target in (p0 + 100, p0 - 100, p0):
                p.wr(sid, ADDR_GOAL, target)
                t0, v = time.time(), p0
                while time.time() - t0 < 2.0:
                    v = p.pos(sid) or v
                    if abs(v - target) <= 15:
                        break
                    time.sleep(0.03)
                got.append(v - p0)
            p.wr(sid, ADDR_TORQUE, 0, 1)
            res.append({"id": sid, "up": round(got[0] * 360 / 4096), "down": round(got[1] * 360 / 4096),
                        "ok": got[0] >= 70 and got[1] <= -70})
            time.sleep(0.5)
        return res
    finally:
        for sid in touched:
            try:
                p.wr(sid, ADDR_TORQUE, 0, 1)
            except OSError:
                pass
        p.close()


def snap(dev: str, path: str) -> None:
    import cv2
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    try:
        if not cap.isOpened():
            raise OSError("CAM_BUSY")
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        frame = None
        for _ in range(6):          # the first frames of a webcam are often dark
            ok, f = cap.read()
            if ok:
                frame = f
        if frame is None:
            raise OSError("CAM_NOFRAME")
        frame = cv2.resize(frame, (320, int(320 * frame.shape[0] / frame.shape[1])))
        cv2.imwrite(path, frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
    finally:
        cap.release()


def main(argv: list[str]) -> int:
    cmd = argv[0] if argv else ""
    try:
        if cmd == "scan":
            out(ok=True, **scan())
        elif cmd == "listen":
            out(**listen(float(argv[1])))
        elif cmd in ("setid", "renumber", "jog"):
            dev = argv[1]
            if users(dev):
                out(ok=False, msg="BUSY")
                return 1
            if cmd == "setid":
                p = Port(dev)
                try:
                    old = check_one(p)
                finally:
                    p.close()
                new = int(argv[2])
                if old != new:
                    change_ids(dev, [(old, new)])
                out(ok=True, old=old, new=new)
            elif cmd == "renumber":
                steps = [tuple(int(x) for x in s.split(":")) for s in argv[2].split(",") if s]
                change_ids(dev, steps)
                out(ok=True, steps=steps)
            else:
                out(ok=True, results=jog(dev, [int(x) for x in argv[2].split(",")]))
        elif cmd == "snap":
            snap(argv[1], argv[2])
            out(ok=True)
        else:
            out(ok=False, msg="unknown command")
            return 2
    except (ValueError, OSError) as e:
        out(ok=False, msg=str(e)[:160])
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
