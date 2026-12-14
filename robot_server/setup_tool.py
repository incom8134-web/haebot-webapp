#!/usr/bin/env python3
"""Robot setup page, hardware side. Runs as its own short process for each command (a stuck USB board
can never hang the server) and prints one line: @SETUP {json}.

Reuses the old code: the device list and the board names come from the old registration program
(so101_device_setup.py: USB devices, udev registry, role states), ID changes from the old servo tester
(so101_servo_tester.Bus.change_id), "who has this port open" from scan_servos.users_of.

  setup_tool.py scan                       boards (motor IDs, shared IDs), cameras, lidar, role states. Read only
                                           A board that sends back every byte it receives (kind 'echo') is refused
                                           everywhere: @SETUP {"ok": false, "msg": "ECHO"}, nothing is written to it
  setup_tool.py configure arm|wheels [--board DEV] [--fresh] [--exclude DEV,..]
                                           plug the motors in one at a time, each new one gets the next number.
                                           Reads 'skip' / 'finish' on stdin, prints one @SETUP event per line
  setup_tool.py unpark DEV                 motor 1 back from its parking ID after a killed run
  setup_tool.py jog DEV ID[,ID...]         gentle arm test: each motor +9, -9 degrees, back, torque off
  setup_tool.py snap VIDEO OUT.jpg         one picture from a camera
  setup_tool.py apply                      the registration program's --apply, but an old name whose device is gone
                                           never blocks a new name (setup_logic.apply_blockers). Moves nothing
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


ECHO_HELP = ("This board sends back everything it receives, so no motor can be read. "
             "Check its jumper caps (USB mode) and its power.")


class Echo(OSError):
    """The board sends back every byte it receives: every motor ID looks present."""

    def __init__(self):
        super().__init__("ECHO")


def echoes(ph) -> bool:
    """Ping an ID no motor has (setup_logic.ECHO_ID) and look at the raw reply: our own packet means an echo."""
    sent = sl.ping_packet(sl.ECHO_ID)
    ph.ser.reset_input_buffer()
    ph.writePort(sent)
    got, end = b"", time.time() + 0.1
    while time.time() < end and not sl.is_echo(sent, got):
        got += bytes(ph.readPort(64))
        time.sleep(0.002)
    return sl.is_echo(sent, got)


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
        if echoes(self.ph):
            self.close()
            raise Echo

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


def backend(ds):
    """The old registration program's device list: the real one, or its test list (SO101_FAKE_DEVICES)."""
    return ds.FakeBackend(ds.FAKE_DEVICES) if ds.FAKE_DEVICES else ds.RealBackend()


def scan() -> dict:
    import so101_device_setup as ds  # old code: USB devices and the udev registry
    devices = backend(ds).scan()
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
                except Echo:
                    row.update(ids=[], shared=[], echo=True)
                except OSError as e:
                    row.update(ids=[], shared=[], error=str(e)[:80])
                row["kind"] = sl.board_kind(row["ids"], row["shared"], row.get("echo", False))
                row["issues"] = sl.board_issues(row["kind"], row["ids"], row["shared"])
            boards.append(row)
        elif d.cams:
            n = d.color_nodes()[0]
            cams.append({"dev": n.dev, "product": d.title, "port": ds.port_of(n.id_path), "top": d.vid == ORBBEC_VID,
                         "role": owner.get(os.path.realpath(n.dev))})
    return {"boards": boards, "cameras": cams, "lidars": lidars, "roles": roles}


def apply() -> dict:
    """Apply the staged names with the old program's own functions. Its --apply refuses as long as ANY name needs
    naming again, so the old robot's wrist cameras (registered by a USB port that is empty now) blocked every
    new name. Here such an old name is kept exactly as it is and only a name that would change is checked."""
    import so101_device_setup as ds  # old code: the registry, its rule lines and the passwordless apply
    sysreg, reg = ds.load_registries()
    reg.resolve_modes(backend(ds).scan())
    bad = sl.apply_blockers({k: (e.problem, ds.rule_line(e)) for k, e in reg.entries.items()},
                            {k: ds.rule_line(e) for k, e in sysreg.entries.items()})
    if bad:
        print("needs naming again: " + ", ".join(bad), file=sys.stderr)
        raise OSError("NEEDS_RENAME")
    kept = sorted(k for k, e in reg.entries.items() if e.problem)
    if reg.body() == sysreg.body():
        return {"changed": False, "kept": kept}
    if not (ds.TEST_MODE or os.geteuid() == 0 or ds.passwordless_ok()):
        raise OSError("NEEDS_PASSWORD")      # never wait for a password nobody can type
    ok, msg = ds.apply_rules(reg, "cli")
    print(msg, file=sys.stderr)
    if not ok:
        raise OSError("REGISTER_FAILED")
    return {"changed": True, "kept": kept}


class Commands:
    """Lines from the server on stdin: 'skip' (this motor is not there yet), 'finish' (stop here for now)."""

    def __init__(self):
        import queue
        import threading
        self.q = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in sys.stdin:
            self.q.put(line.strip())

    def get(self) -> str | None:
        try:
            return self.q.get_nowait()
        except Exception:  # noqa: BLE001 - queue.Empty
            return None


class Finish(Exception):
    pass


def free_boards(exclude: set[str]) -> list[str]:
    return [d for d in sorted(glob.glob("/dev/serial/by-id/*")) if "Silicon_Labs" not in d
            and d not in exclude and os.path.realpath(d) not in exclude and not users(d)]


def find_board(kind: str, exclude: set[str], cmds: Commands) -> str:
    """Which board this part is on: the only free board that already holds such motors, else the board where
    a motor is turned by hand or a new motor appears (its cable was just plugged in)."""
    cands = free_boards(exclude)
    ports, ids0, echo = {}, {}, False
    try:
        for d in cands:
            try:
                ports[d] = Port(d)
            except Echo:
                echo = True
                continue
            except OSError:
                continue
            ids0[d] = {i for i in sl.SCAN_IDS if ports[d].ping(i)}
        other = "arm" if kind == "wheels" else "wheels"     # an arm never takes the wheel board, and the other way round
        for d in [d for d in ports if ids0[d] and sl.board_kind(sorted(ids0[d]), []) == other]:
            ports.pop(d).close()
        if not ports:
            raise Echo() if echo else OSError("NO_BOARDS")
        if len(ports) == 1:
            return next(iter(ports))
        out(ev="board_wait")
        hist, still, next_ping = {}, {}, 0.0
        while True:
            c = cmds.get()
            if c == "finish":
                raise Finish
            if time.time() >= next_ping:          # a new motor on a board: its cable was just plugged in
                next_ping = time.time() + 1.0
                for d, p in ports.items():
                    if {i for i in sl.SCAN_IDS if p.ping(i)} - ids0[d]:
                        return d
            for d, p in ports.items():             # an arm moved by hand
                for i in ids0[d]:
                    v = p.pos(i)
                    if v is None:
                        continue
                    h = hist.setdefault((d, i), [])
                    if h and abs((v - h[-1] + 2048) % 4096 - 2048) >= 3:
                        still[(d, i)] = time.time()
                    h.append(v)
            best = sl.picked({k: sl.travel(h) for k, h in hist.items()})
            if best and time.time() - still.get(best, 0) > 0.6:
                return best[0]
            time.sleep(0.03)
    finally:
        for p in ports.values():
            p.close()


def configure(kind: str, board: str, fresh: bool, exclude: set[str]) -> None:
    """Plug the motor cables in one at a time; each new motor gets the next number (setup_logic.cfg_targets).
    Motors that already have their number are kept. Events go out as @SETUP lines (ev=...)."""
    from so101_servo_tester import Bus  # old code: the lerobot ID-change order
    cmds = Commands()
    targets = sl.cfg_targets(kind)
    if not board:
        try:
            board = find_board(kind, exclude, cmds)
        except Finish:
            out(ev="end", ids=[])
            return
    bus = Bus(board, BAUD)
    if echoes(bus.ph):                             # every ID would look present: refuse before anything is written
        bus.close()
        raise Echo
    out(ev="board", dev=board)
    ping = lambda: {i for i in sl.SCAN_IDS if bus.ping(i) is not None}  # noqa: E731
    clean = lambda i: sum(bus.pk.read2ByteTxRx(bus.ph, i, ADDR_POS)[1] == bus.OK for _ in range(10)) >= 9  # noqa: E731
    parked = False
    try:
        if fresh:                                  # start over: every motor cable off this board first
            out(ev="unplug")
            while ping():
                if cmds.get() == "finish":
                    raise Finish
                time.sleep(0.5)
        present = ping()
        if kind == "arm" and sl.PARK_ID in present and 1 not in present:
            parked = True                          # left parked by an interrupted run
        elif sl.park_needed(kind, present, targets):
            if bus.change_id(1, sl.PARK_ID) is None:
                raise OSError("motor 1 did not answer after parking")
            parked = True
            present = (present - {1}) | {sl.PARK_ID}
        known = set(present)
        for tgt in targets:
            if tgt in known or (tgt == 1 and parked):
                out(ev="have", id=tgt)
                continue
            out(ev="prompt", id=tgt)
            warned = None
            while True:
                c = cmds.get()
                if c == "skip":
                    out(ev="skip", id=tgt)
                    break
                if c == "finish":
                    raise Finish
                new = ping() - known
                code = None
                if len(new) > 1:
                    code = "MANY_NEW"
                elif new:
                    old = new.pop()
                    if not clean(old):
                        code = "ONE_MOTOR"           # two new motors arrived on the same ID
                    else:
                        if old != tgt and bus.change_id(old, tgt) is None:
                            raise OSError(f"motor {tgt} did not answer after the change")
                        known.add(tgt)
                        out(ev="set", old=old, id=tgt)
                        break
                if code != warned:
                    out(ev="warn", code=code)
                    warned = code
                time.sleep(0.4)
    except Finish:
        pass
    finally:
        try:
            now = ping()
            if parked and 1 not in now and sl.PARK_ID in now:
                bus.change_id(sl.PARK_ID, 1)
            out(ev="end", ids=sorted(ping()))
        finally:
            bus.close()


def unpark(dev: str) -> bool:
    """After a run that was killed: motor 1 back from its parking ID, if nothing else took ID 1."""
    from so101_servo_tester import Bus
    bus = Bus(dev, BAUD)
    try:
        if bus.ping(1) is None and bus.ping(sl.PARK_ID) is not None:
            return bus.change_id(sl.PARK_ID, 1) is not None
        return False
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
        elif cmd == "configure":       # configure KIND [--board DEV] [--fresh] [--exclude DEV,DEV]
            args = argv[2:]
            opt = lambda k: args[args.index(k) + 1] if k in args else ""  # noqa: E731
            configure(argv[1], opt("--board"), "--fresh" in args, {x for x in opt("--exclude").split(",") if x})
        elif cmd in ("jog", "unpark"):
            dev = argv[1]
            if users(dev):
                out(ok=False, msg="BUSY")
                return 1
            if cmd == "jog":
                out(ok=True, results=jog(dev, [int(x) for x in argv[2].split(",")]))
            else:
                out(ok=True, done=unpark(dev))
        elif cmd == "snap":
            snap(argv[1], argv[2])
            out(ok=True)
        elif cmd == "apply":
            out(ok=True, **apply())
        else:
            out(ok=False, msg="unknown command")
            return 2
    except (ValueError, OSError) as e:
        out(ok=False, msg=str(e)[:160])
        if isinstance(e, Echo):
            print(ECHO_HELP, file=sys.stderr, flush=True)   # for a person running the tool by hand
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
