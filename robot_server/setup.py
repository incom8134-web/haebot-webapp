"""Robot setup page: makes a new robot usable without typing serial numbers or editing code.

Boards get their names (/dev/so101_*) through the old registration program (~/so101/run_device_setup.sh,
which applies without a password through its root helper), motors get the standard IDs (setup_logic),
the arms and wheels are found by turning them by hand, the arms are calibrated with LeRobot.
Hardware work runs in robot_server/setup_tool.py, one short process per command.
Only the unlocked engineer reaches this (main.py ENGINEER_ACTIONS).
"""
from __future__ import annotations

import json
import logging
import os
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
LISTEN_S = 20
MOVE_JOB = "setup_move"   # a wheel turn or the arm test: killed by E-STOP like the other arm programs
CALIB_JOB = "calib"
REGISTER_ROLES = set(sl.ARM_ROLES) | set(sl.CAM_ROLES) | {"base", "lidar"}


class Refuse(Exception):
    """A known reason, sent to the page as a code it translates."""


class RobotSetup:
    MOCK_LISTEN_S = 2.0      # the pretend robot "moves" an arm or wheel after this long

    def __init__(self, robot):
        self.r = robot
        self.mock = robot.mock
        self.scan: dict | None = None
        self.busy: dict | None = None          # {"cmd", "what", "until"} while a command runs
        self.wheels: dict[str, int] = {}       # wheel position -> the ID that turned
        self.last: dict | None = None          # the last finished command: {"cmd", "what", "ok", "msg", "data", "t"}
        self.jog: dict[str, list] = {}         # arm role -> the arm test's results
        self.calib_role: str | None = None
        self.spin: tuple[str, float] | None = None   # (wheel board, start time) of the last wheel test: E-STOP checks it
        self._lock = threading.Lock()

    # ---------------------------------------------------------------- view
    def snapshot(self) -> dict:
        job = self.r.jobs.get(CALIB_JOB)
        return {"scan": self.scan, "busy": self.busy, "wheels": self.wheels, "last": self.last, "jog": self.jog,
                "standard": sl.WHEELS, "joints": sl.ARM_JOINTS, "mock": self.mock,
                "calib": {"files": {r: self._calib_file_info(r) for r in sl.ARM_ROLES},
                          "role": self.calib_role, "running": bool(job and job.running),
                          "lines": job.output()[-8:] if job and self.calib_role else []}}

    def _calib_path(self, role: str) -> Path:
        from .robot import HF_CALIB
        kind = ("robots", "so101_follower") if role.endswith("follower") else ("teleoperators", "so101_leader")
        return HF_CALIB / kind[0] / kind[1] / f"{role}.json"

    def _calib_file_info(self, role: str) -> dict | None:
        p = self._calib_path(role)
        try:
            return {"t": p.stat().st_mtime}
        except OSError:
            return None

    # ------------------------------------------------------------ commands
    def command(self, cmd: str, msg: dict, who: str) -> tuple[bool, str]:
        if cmd == "calib_next":     # Enter for LeRobot's calibration: never waits for the lock
            return self._calib_next()
        if cmd == "calib_stop":
            ok, text = self.r.jobs.stop(CALIB_JOB)
            return ok, text
        if not self._lock.acquire(blocking=False):
            return False, "SETUP_BUSY"
        what = str(msg.get("role") or msg.get("pos") or msg.get("dev") or "")
        self.busy = {"cmd": cmd, "what": what, "until": time.time() + (LISTEN_S if cmd.startswith("find") else 60)}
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
        if cmd not in ("scan",):
            self.r.event(who, f"setup {cmd} {what}: {'ok' if ok else text}".strip())
        return ok, text

    def _run(self, cmd: str, msg: dict, who: str) -> tuple[bool, str, object]:
        if cmd == "scan":
            self._scan()
            return True, "", None
        if cmd == "find_arm":
            role = self._role(msg, sl.ARM_ROLES)
            got = self._listen()
            if self._board(got["dev"]).get("kind") == "wheels":
                raise Refuse("WHEEL_BOARD")
            self._register(role, got["dev"])
            return True, "", {"role": role, "id": got["id"]}
        if cmd == "find_wheel":
            pos = str(msg.get("pos"))
            if pos not in sl.WHEELS:
                raise Refuse("BAD_ARGS")
            got = self._listen()
            if self._board(got["dev"]).get("kind") not in ("wheels", None):
                raise Refuse("ARM_BOARD")
            # The newest find wins: a wheel that had this ID before is cleared and found again
            # (on the floor, turning one mecanum wheel by hand can turn another one too).
            was = [p for p, i in self.wheels.items() if i == got["id"] and p != pos]
            for p in was:
                del self.wheels[p]
            self.wheels[pos] = got["id"]
            return True, "", {"pos": pos, "id": got["id"], "cleared": was}
        if cmd == "fix_wheels":   # "Save wheels": standard numbers if all four were found, then the board's name
            dev = self._wheel_board()
            if self._board(dev).get("issues"):
                raise Refuse("WHEEL_MOTORS")          # the wheel program stops at once if a wheel motor does not answer
            plan = []
            if len(self.wheels) == len(sl.WHEELS):
                try:
                    plan = sl.wheel_plan(self.wheels)
                except ValueError as e:
                    raise Refuse("SAME_WHEEL") from e
            if plan:
                self._tool("renumber", dev, ",".join(f"{a}:{b}" for a, b in plan))
                self.wheels = dict(sl.WHEELS)
            self._register("base", dev)
            return True, "", {"changes": len(plan) // 2}
        if cmd == "register":
            role = self._role(msg, REGISTER_ROLES)
            dev = str(msg.get("dev", ""))
            if role == "base" and self._board(dev).get("kind") != "wheels":
                raise Refuse("NOT_WHEELS")
            self._register(role, dev)
            if role in sl.CAM_ROLES:
                self.r.refresh_cameras()
            return True, "", {"role": role}
        if cmd == "setid":
            dev, new = str(msg.get("dev", "")), int(msg.get("id") or 0)
            if not 1 <= new <= 12:
                raise Refuse("BAD_ARGS")
            res = self._tool("setid", self._known_dev(dev), str(new))
            self._scan()
            return True, "", res
        if cmd == "spin":
            pos = str(msg.get("pos"))
            if pos not in sl.WHEELS:
                raise Refuse("BAD_ARGS")
            return True, "", self._spin(self._wheel_board(), sl.WHEELS[pos], who)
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

    def _board(self, dev: str) -> dict:
        for b in (self.scan or {}).get("boards", []):
            if dev in (b["dev"], b.get("tty")) or os.path.realpath(dev) == os.path.realpath(b["dev"]):
                return b
        return {}

    def _known_dev(self, dev: str) -> str:
        b = self._board(dev)
        if not b:
            raise Refuse("NO_BOARD")
        return b["dev"]

    def _wheel_board(self) -> str:
        boards = [b for b in (self.scan or {}).get("boards", []) if b.get("kind") == "wheels"]
        if len(boards) != 1:
            raise Refuse("NO_WHEEL_BOARD" if not boards else "TWO_WHEEL_BOARDS")
        return boards[0]["dev"]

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
            raise Refuse(res.get("msg") or "FAILED")
        return res

    def _scan(self) -> None:
        if self.r.jobs.running(MOVE_JOB):
            raise Refuse("SETUP_BUSY")
        res = self._tool("scan")
        res.pop("ok", None)
        self.scan = {**res, "t": time.time()}

    def _listen(self) -> dict:
        res = self._tool("listen", str(LISTEN_S), timeout=LISTEN_S + 15)
        if not self.scan:
            self._scan()
        return res

    def _register(self, role: str, dev: str) -> None:
        """Name a device through the old registration program, then apply (no password: its root helper)."""
        if self.mock:
            self._mock_register(role, dev)
            return
        if not dev.startswith("/dev/"):
            raise Refuse("BAD_ARGS")
        tool = self.r.so101 / "run_device_setup.sh"
        env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
        for args in (["--assign", role, dev, "--yes"], ["--apply"]):
            with self.r.bus_lock:
                p = subprocess.run([str(tool), *args], capture_output=True, text=True, timeout=90, env=env)
            if p.returncode != 0:
                log.warning("registration %s: %s", args[0], (p.stdout + p.stderr)[-600:])
                raise Refuse("REGISTER_FAILED")
        time.sleep(1.0)        # udev makes the new /dev/so101_* link
        self._scan()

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
        tool = self.r.so101 / "run_device_setup.sh"
        env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
        for args in [["--remove", k] for k in gone] + [["--apply"]]:
            p = subprocess.run([str(tool), *args], capture_output=True, text=True, timeout=90, env=env)
            if p.returncode != 0:
                log.warning("registration %s: %s", args[0], (p.stdout + p.stderr)[-600:])
                raise Refuse("REGISTER_FAILED")
        self._scan()
        return {"removed": gone}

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
        b = next((b for b in (self.scan or {}).get("boards", []) if b.get("role") == role), None)
        if not b:
            raise Refuse("NOT_NAMED")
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
        """LeRobot's own calibration (two Enter presses, sent from the page). First every motor target is set
        to where the motor is (servo_sync.py), because lerobot-calibrate switches torque on and a stale target
        would make the arm jump. The old calibration file is kept next to the new one."""
        port = f"/dev/so101_{role}"
        if not self.mock and not os.path.exists(port):
            raise Refuse("NOT_NAMED")
        if not self.mock:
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
        dev = self.spin[0]
        try:
            subprocess.run([sys.executable, str(HERE / "wheel_stop.py"), dev], capture_output=True, text=True, timeout=10)
        except subprocess.TimeoutExpired:
            return "setup wheel check: no answer"
        return "setup wheel checked"

    # ---------------------------------------------------------------- mock
    def _mock_tool(self, args: tuple) -> dict:
        """Pretend robot for the page: two arm boards (one motor missing), a wheel board, two webcams."""
        if args[0] == "scan":
            if self.scan:
                return {**self.scan, "ok": True}
            boards = [
                {"dev": "/dev/serial/by-id/mock-arm-A", "tty": "/dev/ttyACM0", "serial": "MOCKA", "product": "USB Single Serial",
                 "port": "2.2.4.3", "role": None, "ids": [1, 2, 3, 4, 5], "shared": [], "volt": 12.2},
                {"dev": "/dev/serial/by-id/mock-arm-B", "tty": "/dev/ttyACM1", "serial": "MOCKB", "product": "USB Single Serial",
                 "port": "2.2.4.4", "role": None, "ids": [1, 2, 3, 4], "shared": [], "volt": 12.2},
                {"dev": "/dev/serial/by-id/mock-wheels", "tty": "/dev/ttyACM2", "serial": "MOCKW", "product": "USB Single Serial",
                 "port": "2.4", "role": None, "ids": [1], "shared": [1], "volt": 12.1}]
            for b in boards:
                b["kind"] = sl.board_kind(b["ids"], b["shared"])
                b["issues"] = sl.board_issues(b["kind"], b["ids"], b["shared"])
            roles = {k: {"state": "off", "dev": None, "registered": True, "since": "2026-09-01"} for k in
                     ("left_follower", "right_follower", "left_leader", "right_leader", "base", "cam_head", "cam_left_wrist", "cam_right_wrist")}
            roles["lidar"] = {"state": "none", "dev": None, "registered": False}
            return {"ok": True, "boards": boards, "lidars": [{"dev": "/dev/ttyUSB0", "serial": "", "product": "CP2102", "port": "2.1", "role": None}],
                    "cameras": [{"dev": "/dev/video0", "product": "Orbbec Gemini 336", "port": "1.1", "top": True, "role": None},
                                {"dev": "/dev/video4", "product": "HD Camera", "port": "2.3", "top": False, "role": None},
                                {"dev": "/dev/video8", "product": "HD Camera", "port": "2.4.2", "top": False, "role": None}],
                    "roles": roles}
        if args[0] == "listen":
            time.sleep(self.MOCK_LISTEN_S)
            boards = (self.scan or {}).get("boards", [])
            busy = self.busy or {}
            if busy.get("cmd") == "find_wheel":
                w = next((b for b in boards if b.get("kind") == "wheels"), None)
                if not w:
                    return {"ok": False, "msg": "NOTHING_MOVED"}
                free = [i for i in w["ids"] if i not in self.wheels.values()]
                return {"ok": True, "dev": w["dev"], "id": free[0] if free else w["ids"][0], "deg": 40}
            taken = {b["dev"] for b in boards if b.get("role")}
            arm = next((b for b in boards if b.get("kind") == "arm" and b["dev"] not in taken), None)
            if not arm:
                return {"ok": False, "msg": "NOTHING_MOVED"}
            return {"ok": True, "dev": arm["dev"], "id": 2, "deg": 35}
        if args[0] == "setid":
            for b in self.scan["boards"]:
                if b["dev"] == args[1]:
                    if b["kind"] == "new":
                        b["ids"], b["shared"] = [7, 8, 9, 10], []      # pretend the four were set one by one
                    elif int(args[2]) not in b["ids"]:
                        b["ids"] = sorted(b["ids"] + [int(args[2])])
                    b["kind"] = sl.board_kind(b["ids"], b["shared"])
                    b["issues"] = sl.board_issues(b["kind"], b["ids"], b["shared"])
            return {"ok": True, "old": 1, "new": int(args[2])}
        return {"ok": True}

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
