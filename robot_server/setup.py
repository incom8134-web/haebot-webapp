"""Robot setup page: makes a new robot usable without typing serial numbers or editing code.

Parts (right arm, left arm, wheels, leader arms) are set up by plugging their motor cables in one at a time:
each new motor gets the next number (setup_logic.cfg_targets), missing motors can be skipped and added later,
and at the end the part's board gets its name (/dev/so101_*) through the old registration program
(~/so101/run_device_setup.sh, which applies without a password through its root helper). Then the wrist
cameras, the lidar and the arm calibration (LeRobot). Hardware work runs in robot_server/setup_tool.py.
Only the unlocked engineer reaches this (main.py ENGINEER_ACTIONS).
"""
from __future__ import annotations

import glob
import json
import logging
import os
import queue
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

from . import setup_logic as sl
from .jobs import JobSpec

log = logging.getLogger("kiro.setup")
HERE = Path(__file__).resolve().parent
MOVE_JOB = "setup_move"   # a wheel turn or the arm test: killed by E-STOP like the other arm programs
CALIB_JOB = "calib"
CFG_JOB = "setup_cfg"     # plugging motors in one at a time (writes IDs, never moves anything)
PART_ROLES = set(sl.ARM_ROLES) | {"base"}
REGISTER_ROLES = set(sl.ARM_ROLES) | set(sl.CAM_ROLES) | {"base", "lidar"}


class Refuse(Exception):
    """A known reason, sent to the page as a code it translates."""


class RobotSetup:
    MOCK_STEP_S = 1.5        # the pretend robot "plugs in" the next motor after this long

    def __init__(self, robot):
        self.r = robot
        self.mock = robot.mock
        self.scan: dict | None = None
        self.busy: dict | None = None          # {"cmd", "what"} while a short command runs
        self.cfg: dict | None = None           # the plug-in session (see cfg_start)
        self.last: dict | None = None          # the last finished command: {"cmd", "what", "ok", "msg", "data", "t"}
        self.jog: dict[str, list] = {}         # arm role -> the arm test's results
        self.calib_role: str | None = None
        self.spin: tuple[str, float] | None = None   # (wheel board, start time) of the last wheel test: E-STOP checks it
        self._lock = threading.Lock()
        self._mock_q: queue.Queue | None = None
        self.watch = sl.PlugWatch()            # a USB device plugged in or out: scan again by itself

    # ---------------------------------------------------------------- view
    def snapshot(self) -> dict:
        self._cfg_check()
        self._watch()
        job = self.r.jobs.get(CALIB_JOB)
        return {"scan": self.scan, "found": sl.found(self.scan) if self.scan else [],
                "busy": self.busy, "cfg": self.cfg, "last": self.last, "jog": self.jog,
                "wheels": sl.WHEELS, "wheel_order": sl.WHEEL_ORDER, "targets": {"arm": sl.cfg_targets("arm"), "wheels": sl.cfg_targets("wheels")},
                "mock": self.mock,
                "calib": {"files": {r: self._calib_file_info(r) for r in sl.ARM_ROLES},
                          "role": self.calib_role, "running": bool(job and job.running),
                          "lines": job.output()[-8:] if job and self.calib_role else []}}

    def _calib_path(self, role: str) -> Path:
        from .robot import HF_CALIB
        kind = ("robots", "so101_follower") if role.endswith("follower") else ("teleoperators", "so101_leader")
        return HF_CALIB / kind[0] / kind[1] / f"{role}.json"

    def _calib_file_info(self, role: str) -> dict | None:
        try:
            return {"t": self._calib_path(role).stat().st_mtime}
        except OSError:
            return None

    # ------------------------------------------------------------ commands
    def command(self, cmd: str, msg: dict, who: str) -> tuple[bool, str]:
        quick = {"calib_next": self._calib_next, "calib_stop": lambda: self.r.jobs.stop(CALIB_JOB),
                 "cfg_skip": lambda: self._cfg_send("skip"), "cfg_finish": lambda: self._cfg_send("finish"),
                 "cfg_close": self._cfg_close}
        if cmd in quick:                       # never wait for the lock: these steer something already running
            return quick[cmd]()
        if self.r.jobs.running(CFG_JOB) or (self.cfg and self.cfg.get("phase") in ("board", "unplug", "motors", "saving")):
            return False, "SETUP_BUSY"
        if not self._lock.acquire(blocking=False):
            return False, "SETUP_BUSY"
        what = str(msg.get("role") or msg.get("pos") or msg.get("dev") or "")
        self.busy = {"cmd": cmd, "what": what}
        try:
            ok, text, data = self._run(cmd, msg, who)
        except Refuse as e:
            ok, text, data = False, str(e), None
        except Exception as e:  # noqa: BLE001 - the page must hear about it
            log.exception("setup %s", cmd)
            ok, text, data = False, f"Error: {e}", None
        finally:
            self.busy = None
            self._lock.release()
        self.last = {"cmd": cmd, "what": what, "ok": ok, "msg": text, "data": data, "t": time.time()}
        if cmd != "scan":
            self.r.event(who, f"setup {cmd} {what}: {'ok' if ok else text}".strip())
        return ok, text

    def _run(self, cmd: str, msg: dict, who: str) -> tuple[bool, str, object]:
        if cmd == "scan":
            self._scan()
            return True, "", None
        if cmd == "cfg_start":
            return self._cfg_start(self._role(msg, PART_ROLES), bool(msg.get("fresh")), who) + (None,)
        if cmd == "register":
            role = self._role(msg, REGISTER_ROLES)
            self._register(role, str(msg.get("dev", "")))
            if role in sl.CAM_ROLES:
                self.r.refresh_cameras()
            return True, "", {"role": role}
        if cmd == "spin":
            pos = str(msg.get("pos"))
            if pos not in sl.WHEELS:
                raise Refuse("BAD_ARGS")
            return True, "", self._spin(self._named_board("base")["dev"], sl.WHEELS[pos], who)
        if cmd == "jog":
            role = self._role(msg, sl.ARM_ROLES)
            why = self.r._arm_ok("left" if role.startswith("left") else "right") if role.endswith("follower") else None
            if why:
                raise Refuse(why)
            res = self._jog(role, who)
            self.jog[role] = res
            return True, "", res
        if cmd == "forget":
            return True, "", self._forget()
        if cmd == "calibrate":
            return self._calibrate(self._role(msg, sl.ARM_ROLES), who) + (None,)
        raise Refuse("BAD_ARGS")

    # -------------------------------------------------------------- pieces
    def _role(self, msg: dict, allowed) -> str:
        role = str(msg.get("role", ""))
        if role not in allowed:
            raise Refuse("BAD_ARGS")
        return role

    def _named_board(self, role: str) -> dict:
        if not self.scan:
            self._scan()
        b = next((b for b in self.scan.get("boards", []) if b.get("role") == role), None)
        if not b:
            raise Refuse("NOT_NAMED")
        return b

    def _tool(self, *args: str, timeout: float = 60) -> dict:
        if self.mock:
            return self._mock_tool(args)
        with self.r.bus_lock:   # the tool also skips any port another program has open
            try:
                p = subprocess.run([sys.executable, str(HERE / "setup_tool.py"), *args], capture_output=True, text=True,
                                   timeout=timeout, env={**os.environ, "KIRO_SO101_DIR": str(self.r.so101)})
            except subprocess.TimeoutExpired as e:
                raise Refuse("NO_ANSWER") from e
        line = next((x for x in reversed(p.stdout.splitlines()) if x.startswith("@SETUP ")), None)
        if line is None:
            raise Refuse((p.stderr.strip().splitlines() or ["setup tool failed"])[-1][:160])
        res = json.loads(line[7:])
        if not res.get("ok"):
            log.warning("setup tool %s: %s %s", args[0], res.get("msg"), p.stderr.strip()[-400:])
            raise Refuse(res.get("msg") or "FAILED")
        return res

    def _scan(self) -> None:
        if self.r.jobs.running(MOVE_JOB) or self.r.jobs.running(CFG_JOB):
            raise Refuse("SETUP_BUSY")
        sig, res = self._usb_sig(), None
        try:
            res = self._tool("scan")
        finally:                               # also after a failure: a stuck board is not scanned again and again
            self.watch.scanned(sig, time.time(), bool(res) and sl.unread_new(res))
        res.pop("ok", None)
        self.scan = {**res, "t": time.time()}

    def _usb_sig(self) -> tuple:
        """Which serial boards and cameras are plugged in, and where: cheap enough to read every second."""
        if self.mock:
            return ()
        nodes = glob.glob("/sys/class/tty/ttyACM*") + glob.glob("/sys/class/tty/ttyUSB*") + glob.glob("/sys/class/video4linux/video*")
        return tuple(sorted(os.path.realpath(n) for n in nodes))

    def _watch(self) -> None:
        """Plug in and click: once the Robot setup page has scanned, a board or camera plugged in or out makes a
        new scan by itself (read only), so the page can show "New board found" without pressing Scan."""
        if self.mock or self.scan is None or self._lock.locked() or any(self.r.jobs.running(j) for j in (MOVE_JOB, CFG_JOB, CALIB_JOB)):
            return
        if self.watch.due(self._usb_sig(), time.time()):
            threading.Thread(target=self._auto_scan, daemon=True).start()

    def _auto_scan(self) -> None:
        if not self._lock.acquire(blocking=False):
            return
        self.busy = {"cmd": "scan", "what": "auto"}
        try:
            self._scan()
        except Refuse as e:
            log.info("setup: scan after a USB change: %s", e)
        except Exception:  # noqa: BLE001
            log.exception("setup: scan after a USB change")
        finally:
            self.busy = None
            self._lock.release()

    def _register(self, role: str, dev: str) -> None:
        """Name a device through the old registration program, then apply (no password: its root helper).
        Wrist cameras of one model all report the same serial, so a camera never takes over another camera's
        name because of it (--twin): they are told apart by USB port. setup_tool.py apply keeps old names whose
        device is gone exactly as they are instead of refusing like the program's own --apply."""
        if self.mock:
            self._mock_register(role, dev)
            return
        if not dev.startswith("/dev/"):
            raise Refuse("BAD_ARGS")
        self._registration([["--assign", role, dev, "--yes"] + (["--twin"] if role in sl.CAM_ROLES else [])])
        self._tool("apply", timeout=90)
        time.sleep(1.0)        # udev makes the new /dev/so101_* link
        self._scan()

    def _registration(self, steps: list[list[str]]) -> None:
        tool = self.r.so101 / "run_device_setup.sh"
        env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
        for args in steps:
            with self.r.bus_lock:
                p = subprocess.run([str(tool), *args], capture_output=True, text=True, timeout=90, env=env)
            if p.returncode != 0:
                log.warning("registration %s: %s", args[0], (p.stdout + p.stderr)[-600:])
                raise Refuse("REGISTER_FAILED")

    def _forget(self) -> dict:
        """Remove the registrations of devices that are not plugged in (the old robot's boards and cameras).
        The registration program keeps a copy of every rules file it replaces."""
        if not self.scan:
            self._scan()
        gone = [k for k, v in self.scan["roles"].items() if v.get("registered") and v.get("state") == "off"]
        if not gone:
            return {"removed": []}
        if self.mock:
            for k in gone:
                self.scan["roles"][k] = {"state": "none", "dev": None, "registered": False}
            return {"removed": gone}
        self._registration([["--remove", k] for k in gone])
        self._tool("apply", timeout=90)
        self._scan()
        return {"removed": gone}

    # ------------------------------------------------- plug-in session (parts)
    def _cfg_start(self, role: str, fresh: bool, who: str) -> tuple[bool, str]:
        """Set up a part: find its board, then each missing motor gets its number as its cable is plugged in."""
        if not self.scan:
            self._scan()
        kind = "wheels" if role == "base" else "arm"
        mine = next((b for b in self.scan.get("boards", []) if b.get("role") == role), None)
        others = [b["dev"] for b in self.scan.get("boards", []) if b.get("role") and b.get("role") != role]
        targets = sl.cfg_targets(kind)
        self.cfg = {"role": role, "kind": kind, "fresh": fresh, "phase": "board", "board": mine["dev"] if mine else None,
                    "items": {str(t): "todo" for t in targets}, "order": targets, "current": None, "warn": None,
                    "msg": "", "ended": False, "t": time.time()}
        if self.mock:
            self._mock_q = queue.Queue()
            threading.Thread(target=self._mock_cfg, args=(role, kind, fresh), daemon=True).start()
            return True, ""
        cmd = [sys.executable, "-u", str(HERE / "setup_tool.py"), "configure", kind]
        if mine:
            cmd += ["--board", mine["dev"]]
        if fresh:
            cmd += ["--fresh"]
        if others:
            cmd += ["--exclude", ",".join(others)]
        devs = {b["dev"] for b in self.scan.get("boards", [])} | {os.path.realpath(b["dev"]) for b in self.scan.get("boards", [])}
        ok, text = self.r._start(CFG_JOB, JobSpec(cmd, frozenset(devs), env={"KIRO_SO101_DIR": str(self.r.so101)}, stdin=True,
                                                  on_line=self._cfg_line, label=f"set up {role}", stop_wait=3.0), who)
        if not ok:
            self.cfg = None
        return ok, text

    def _cfg_line(self, line: str) -> None:
        """One event from setup_tool.py configure."""
        c = self.cfg
        if c is None or "@SETUP " not in line:
            return
        try:
            ev = json.loads(line.split("@SETUP ", 1)[1])
        except ValueError:
            return
        e, i = ev.get("ev"), str(ev.get("id", ""))
        if e == "board_wait":
            c["phase"] = "board"
        elif e == "board":
            c["board"], c["phase"] = ev.get("dev"), "motors"
        elif e == "unplug":
            c["phase"] = "unplug"
        elif e in ("have", "skip"):
            c["phase"], c["items"][i] = "motors", e
        elif e == "prompt":
            c["phase"], c["items"][i], c["current"], c["warn"] = "motors", "wait", int(i), None
        elif e == "set":
            c["items"][i], c["current"], c["warn"] = "set", None, None
        elif e == "warn":
            c["warn"] = ev.get("code")
        elif e == "end":
            c["ended"], c["current"] = True, None
            threading.Thread(target=self._cfg_save, daemon=True).start()
        elif ev.get("ok") is False:          # the tool stopped with a reason
            c["phase"], c["msg"] = "error", ev.get("msg") or "FAILED"

    def _cfg_save(self) -> None:
        """The session ended: the board gets the part's name (also when motors were skipped)."""
        c = self.cfg
        if not c or not c.get("board"):
            if c:
                c["phase"] = "done" if c["phase"] != "error" else "error"
            return
        c["phase"] = "saving"
        while self.r.jobs.running(CFG_JOB):  # the tool closes the port first
            time.sleep(0.1)
        try:
            self._register(c["role"], c["board"])
            c["phase"] = "done"
        except Refuse as e:
            c["phase"], c["msg"] = "error", str(e)
        except Exception as e:  # noqa: BLE001
            log.exception("setup save")
            c["phase"], c["msg"] = "error", str(e)
        self.r.event("setup", f"set up {c['role']}: " + ", ".join(f"{k} {v}" for k, v in c["items"].items()))

    def _cfg_check(self) -> None:
        """A session whose program ended without its end event (stopped, E-STOP, crash): motor 1 back from parking."""
        c = self.cfg
        if self.mock or not c or c.get("ended") or c["phase"] in ("done", "error") or self.r.jobs.running(CFG_JOB):
            return
        c["ended"], c["phase"], c["msg"] = True, "error", "STOPPED"
        if c.get("board") and c["kind"] == "arm":
            threading.Thread(target=lambda: self._quiet_tool("unpark", c["board"]), daemon=True).start()

    def _quiet_tool(self, *args: str) -> None:
        try:
            self._tool(*args)
        except Refuse:
            pass

    def _cfg_send(self, line: str) -> tuple[bool, str]:
        if self.mock and self._mock_q is not None:
            self._mock_q.put(line)
            return True, ""
        job = self.r.jobs.get(CFG_JOB)
        if not job or not job.running:
            return False, "NOT_RUNNING"
        return job.send(line), ""

    def _cfg_close(self) -> tuple[bool, str]:
        if self.r.jobs.running(CFG_JOB) or (self.cfg and self.cfg["phase"] in ("board", "unplug", "motors", "saving")):
            return False, "SETUP_BUSY"
        self.cfg = None
        try:
            self._scan()
        except Refuse:
            pass
        return True, ""

    # ---------------------------------------------------------------- moves
    def _run_move(self, cmd: list[str], dev: str, label: str, timeout: float) -> list[str]:
        """A short program that moves something, as a job: E-STOP kills it like the other arm programs."""
        ok, text = self.r._start(MOVE_JOB, JobSpec(cmd, frozenset({dev, os.path.realpath(dev)}), env=self.r._venv_env(),
                                                     label=label, stop_wait=1.0), "setup")
        if not ok:
            raise Refuse(text)
        end = time.time() + timeout
        while self.r.jobs.running(MOVE_JOB) and time.time() < end:
            time.sleep(0.1)
        if self.r.jobs.running(MOVE_JOB):
            self.r.jobs.kill([MOVE_JOB])
            raise Refuse("NO_ANSWER")
        job = self.r.jobs.get(MOVE_JOB)
        return job.output() if job else []

    def _spin(self, dev: str, sid: int, who: str) -> dict:
        """One wheel, slowly, 2 s, with the old wheel_test.py (it stops the wheel and switches torque off)."""
        if self.mock:
            return {"id": sid, "speed": 600}
        self.spin = (dev, time.time())
        lines = self._run_move([str(self.r.venv / "bin" / "python"), str(self.r.so101 / "wheel_test.py"), "--port", dev,
                                "--id", str(sid), "--seconds", "2"], dev, f"wheel {sid} test", 30)
        speeds = [int(x.split()[-1]) for x in lines if "present_velocity raw" in x and x.split()[-1].lstrip("-").isdigit()]
        if not speeds:
            raise Refuse("NO_ANSWER")
        return {"id": sid, "speed": max(speeds, key=abs)}

    def _jog(self, role: str, who: str) -> list:
        b = self._named_board(role)
        ids = [i for i in b.get("ids", []) if i in sl.ARM_IDS and i not in b.get("shared", [])]
        if not ids:
            raise Refuse("NO_MOTOR")
        if self.mock:
            return [{"id": i, "up": 9, "down": -9, "ok": True} for i in ids]
        lines = self._run_move([sys.executable, str(HERE / "setup_tool.py"), "jog", b["dev"], ",".join(map(str, ids))],
                               b["dev"], f"{role} arm test", 60)
        line = next((x for x in reversed(lines) if "@SETUP " in x), None)
        if line is None:
            raise Refuse("NO_ANSWER")
        res = json.loads(line.split("@SETUP ", 1)[1])
        if not res.get("ok"):
            raise Refuse(res.get("msg") or "FAILED")
        return res["results"]

    def _calibrate(self, role: str, who: str) -> tuple[bool, str]:
        """LeRobot's own calibration (two Enter presses, sent from the page). It needs all six motors. First every
        motor target is set to where the motor is (servo_sync.py), because lerobot-calibrate switches torque on
        and a stale target would make the arm jump. The old calibration file is kept next to the new one."""
        b = self._named_board(role)
        if not set(sl.ARM_IDS) <= set(b.get("ids", [])):
            raise Refuse("NEEDS_SIX")
        port = f"/dev/so101_{role}"
        if not self.mock:
            if not os.path.exists(port):
                raise Refuse("NOT_NAMED")
            with self.r.bus_lock:
                p = subprocess.run([sys.executable, str(HERE / "servo_sync.py"), port], capture_output=True, text=True, timeout=20)
            if p.returncode != 0:
                raise Refuse("SYNC_FAILED")
        f = self._calib_path(role)
        if f.exists():
            shutil.copy2(f, f.with_name(f"{role}_before_setup_{time.strftime('%Y%m%d_%H%M%S')}.json"))
        kind = "robot" if role.endswith("follower") else "teleop"
        typ = "so101_follower" if kind == "robot" else "so101_leader"
        cmd = (self.r._mock_cmd(f"calibrate {role}", 30) if self.mock else
               [str(self.r.venv / "bin" / "lerobot-calibrate"), f"--{kind}.type={typ}", f"--{kind}.port={port}", f"--{kind}.id={role}"])
        self.calib_role = role
        return self.r._start(CALIB_JOB, JobSpec(cmd, frozenset({port}), env=self.r._venv_env(), stdin=True,
                                                label=f"calibrate {role}"), who)

    def _calib_next(self) -> tuple[bool, str]:
        job = self.r.jobs.get(CALIB_JOB)
        if not job or not job.running:
            return False, "NOT_RUNNING"
        return job.send(""), ""

    def snap(self, video: str) -> bytes | None:
        """One JPEG from /dev/<video> (setup_tool.py snap), or None (busy camera, no frame, mock)."""
        import re
        import tempfile
        if self.mock or not re.fullmatch(r"video\d{1,3}", video or ""):
            return None
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / "snap.jpg"
            try:
                p = subprocess.run([sys.executable, str(HERE / "setup_tool.py"), "snap", f"/dev/{video}", str(out)],
                                   capture_output=True, text=True, timeout=15)
            except subprocess.TimeoutExpired:
                return None
            return out.read_bytes() if p.returncode == 0 and out.is_file() else None

    def on_estop(self) -> str:
        """After E-STOP killed a wheel test: make sure that wheel stopped (old wheel_stop.py)."""
        if not self.spin or self.mock or time.time() - self.spin[1] > 40:
            return ""
        try:
            subprocess.run([sys.executable, str(HERE / "wheel_stop.py"), self.spin[0]], capture_output=True, text=True, timeout=10)
        except subprocess.TimeoutExpired:
            return "setup wheel check: no answer"
        return "setup wheel checked"

    # ---------------------------------------------------------------- mock
    def _mock_tool(self, args: tuple) -> dict:
        """Pretend robot for the page: two arm boards (one and two motors missing), new wheel motors, three cameras."""
        if args[0] == "scan":
            if self.scan:
                return {**self.scan, "ok": True}
            boards = [
                {"dev": "/dev/serial/by-id/mock-arm-A", "tty": "/dev/ttyACM0", "serial": "MOCKA", "product": "USB Single Serial",
                 "port": "2.2.4.3", "role": None, "ids": [1, 2, 3, 4, 5], "shared": [], "volt": 12.2},
                {"dev": "/dev/serial/by-id/mock-arm-B", "tty": "/dev/ttyACM1", "serial": "MOCKB", "product": "USB Single Serial",
                 "port": "2.2.4.4", "role": None, "ids": [1, 2, 3, 4], "shared": [], "volt": 12.2},
                {"dev": "/dev/serial/by-id/mock-wheels", "tty": "/dev/ttyACM2", "serial": "MOCKW", "product": "USB Single Serial",
                 "port": "2.4", "role": None, "ids": [], "shared": [], "volt": 12.1}]
            for b in boards:
                self._mock_kind(b)
            roles = {k: {"state": "off", "dev": None, "registered": True, "since": "2026-09-01"} for k in
                     ("left_follower", "right_follower", "left_leader", "right_leader", "base", "cam_head", "cam_left_wrist", "cam_right_wrist")}
            roles["lidar"] = {"state": "none", "dev": None, "registered": False, "since": None}
            return {"ok": True, "boards": boards, "lidars": [{"dev": "/dev/ttyUSB0", "serial": "", "product": "CP2102N", "port": "2.1", "role": None}],
                    "cameras": [{"dev": "/dev/video0", "product": "Orbbec Gemini 336", "port": "1.1", "top": True, "role": None},
                                {"dev": "/dev/video4", "product": "HD Camera", "port": "2.3", "top": False, "role": None},
                                {"dev": "/dev/video8", "product": "HD Camera", "port": "2.4.2", "top": False, "role": None}],
                    "roles": roles}
        return {"ok": True}

    @staticmethod
    def _mock_kind(b: dict) -> None:
        b["kind"] = sl.board_kind(b["ids"], b["shared"])
        b["issues"] = sl.board_issues(b["kind"], b["ids"], b["shared"])

    def _mock_cfg(self, role: str, kind: str, fresh: bool) -> None:
        """The plug-in session on the pretend robot: the next motor is "plugged in" every MOCK_STEP_S."""
        emit = lambda **kw: self._cfg_line("@SETUP " + json.dumps(kw))  # noqa: E731
        q = self._mock_q
        boards = self.scan["boards"]
        b = next((b for b in boards if b.get("role") == role), None)
        if b is None:
            emit(ev="board_wait")
            time.sleep(self.MOCK_STEP_S)
            want = ("wheels", "empty") if kind == "wheels" else ("arm",)
            b = next((x for x in boards if not x.get("role") and x["kind"] in want), None)
        if b is None:
            emit(ok=False, msg="NO_BOARDS")
            return
        emit(ev="board", dev=b["dev"])
        if fresh:
            emit(ev="unplug")
            time.sleep(self.MOCK_STEP_S)
            b["ids"] = []
        for tgt in sl.cfg_targets(kind):
            if tgt in b["ids"]:
                emit(ev="have", id=tgt)
                continue
            emit(ev="prompt", id=tgt)
            end = time.time() + self.MOCK_STEP_S
            cmd = None
            while time.time() < end and cmd is None:
                try:
                    cmd = q.get(timeout=0.05)
                except queue.Empty:
                    pass
            if cmd == "finish":
                break
            if cmd == "skip":
                emit(ev="skip", id=tgt)
                continue
            b["ids"] = sorted(set(b["ids"]) | {tgt})
            self._mock_kind(b)
            emit(ev="set", old=1, id=tgt)
        emit(ev="end", ids=b["ids"])

    def _mock_register(self, role: str, dev: str) -> None:
        if not self.scan:
            self._scan()
        for group in ("boards", "cameras", "lidars"):
            for d in self.scan.get(group, []):
                if d.get("role") == role:
                    d["role"] = None
                if dev in (d["dev"], d.get("tty")):
                    d["role"] = role
        self.scan["roles"][role] = {"state": "ok", "dev": dev, "registered": True, "since": time.strftime("%Y-%m-%d")}
