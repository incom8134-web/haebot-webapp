"""Robot setup page: the pretend robot's flow, and the server's gates (engineer only, confirm, E-STOP)."""
import time

import pytest
from fastapi.testclient import TestClient

from robot_server.base import MockBase
from robot_server.config import Config
from robot_server.main import confirm_action, create_app
from robot_server.robot import Robot
from robot_server.setup import RobotSetup


@pytest.fixture
def cfg(tmp_path, monkeypatch):
    monkeypatch.setattr(RobotSetup, "MOCK_STEP_S", 0.05)
    return Config(pin="4321", so101_dir=str(tmp_path / "so101"), policies_dir=str(tmp_path / "policies"), health_period=60)


def wait_done(s, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end and s.cfg and s.cfg["phase"] not in ("done", "error"):
        time.sleep(0.02)
    return s.cfg


def test_arm_plug_in_session_keeps_what_is_there_and_skips_what_is_missing(cfg):
    s = Robot(cfg, MockBase()).setup
    s.command("scan", {}, "t")
    s.MOCK_STEP_S = 0.3
    assert s.command("cfg_start", {"role": "left_follower"}, "t") == (True, "")
    assert s.command("scan", {}, "t") == (False, "SETUP_BUSY")       # one thing at a time
    time.sleep(0.4)                                                   # board found, motor 6 asked for
    assert s.command("cfg_skip", {}, "t")[0]                          # no gripper yet: add it later
    c = wait_done(s)
    assert c["phase"] == "done", c
    assert c["items"] == {"6": "skip", "5": "have", "4": "have", "3": "have", "2": "have", "1": "have"}
    assert s.scan["roles"]["left_follower"]["state"] == "ok"
    assert s.command("cfg_close", {}, "t")[0] and s.cfg is None


def test_new_wheel_motors_get_their_numbers_as_they_are_plugged_in(cfg):
    s = Robot(cfg, MockBase()).setup
    s.command("scan", {}, "t")
    s.command("cfg_start", {"role": "base"}, "t")
    c = wait_done(s)
    assert c["phase"] == "done", c
    assert c["items"] == {"9": "set", "10": "set", "7": "set", "8": "set"}
    board = next(b for b in s.scan["boards"] if b["role"] == "base")
    assert board["ids"] == [7, 8, 9, 10] and board["kind"] == "wheels"


def test_finish_for_now_saves_the_part(cfg):
    s = Robot(cfg, MockBase()).setup
    s.command("scan", {}, "t")
    s.MOCK_STEP_S = 0.3
    s.command("cfg_start", {"role": "right_follower"}, "t")
    time.sleep(0.4)
    s.command("cfg_finish", {}, "t")
    assert wait_done(s)["phase"] == "done"
    assert s.scan["roles"]["right_follower"]["state"] == "ok"


def test_cameras_forget_and_refusals(cfg):
    s = Robot(cfg, MockBase()).setup
    s.command("scan", {}, "t")
    cam = next(c for c in s.scan["cameras"] if not c["top"])
    assert s.command("register", {"role": "cam_left_wrist", "dev": cam["dev"]}, "t")[0]
    assert s.command("cfg_start", {"role": "cam_left_wrist"}, "t") == (False, "BAD_ARGS")
    assert s.command("jog", {"role": "right_follower"}, "t") == (False, "NOT_NAMED")
    assert s.command("spin", {"pos": "fl"}, "t") == (False, "NOT_NAMED")
    assert s.command("forget", {}, "t")[0]
    assert "left_follower" in s.last["data"]["removed"]
    assert s.command("nonsense", {}, "t") == (False, "BAD_ARGS")


def test_calibration_needs_all_six_motors(cfg):
    s = Robot(cfg, MockBase()).setup
    s.command("scan", {}, "t")
    s.command("cfg_start", {"role": "left_follower"}, "t")          # the 6th motor is "plugged in" by the pretend robot
    wait_done(s)
    s.command("cfg_close", {}, "t")
    s.command("cfg_start", {"role": "right_follower"}, "t")
    s.MOCK_STEP_S = 5
    time.sleep(0.2)
    s.command("cfg_finish", {}, "t")                                  # 4 of 6 motors
    wait_done(s)
    s.command("cfg_close", {}, "t")
    assert s.command("calibrate", {"role": "right_follower"}, "t") == (False, "NEEDS_SIX")
    assert s.command("calibrate", {"role": "left_follower"}, "t")[0]


def test_moves_and_writes_need_a_confirmation():
    for cmd in ("spin", "jog", "calibrate"):
        assert confirm_action({"t": "setup", "cmd": cmd}) == "setup:move"
    assert confirm_action({"t": "setup", "cmd": "forget"}) == "setup:write"
    for cmd in ("scan", "cfg_start", "cfg_skip", "cfg_finish", "register", "calib_next"):
        assert confirm_action({"t": "setup", "cmd": cmd}) is None


def note(ws, about, tries=300):
    for _ in range(tries):
        m = ws.receive_json()
        if m["t"] == "note" and m.get("about") == about:
            return m
    raise AssertionError("no note")


def confirmed(ws, action, msg):
    ws.send_json({"t": "confirm", "action": action})
    for _ in range(300):
        m = ws.receive_json()
        if m["t"] == "confirm":
            assert m["ok"], m
            ws.send_json({**msg, "confirm": m["token"]})
            return
    raise AssertionError("no confirm token")


def test_server_gates(cfg):
    with TestClient(create_app(cfg, MockBase())) as client, client.websocket_connect("/ws?name=Laptop") as op:
        op.send_json({"t": "setup", "cmd": "scan"})
        assert note(op, "setup")["msg"] == "Take control first."
        op.send_json({"t": "take", "pin": "4321"})
        assert note(op, "take")["ok"]
        op.send_json({"t": "setup", "cmd": "scan"})
        assert note(op, "setup")["msg"] == "Unlock the engineer tools first."
        op.send_json({"t": "engineer", "pin": "1111"})
        assert note(op, "engineer")["ok"]
        op.send_json({"t": "setup", "cmd": "scan"})
        assert note(op, "setup")["ok"]
        op.send_json({"t": "setup", "cmd": "spin", "pos": "fl"})
        assert note(op, "setup")["msg"] == "Confirmation required."
        op.send_json({"t": "estop", "on": True})
        assert note(op, "estop")["ok"]
        confirmed(op, "setup:move", {"t": "setup", "cmd": "spin", "pos": "fl"})
        assert note(op, "setup")["msg"] == "E-STOP is on."
        op.send_json({"t": "setup", "cmd": "cfg_start", "role": "base"})   # writes motor IDs: not during E-STOP
        assert note(op, "setup")["msg"] == "E-STOP is on."
        op.send_json({"t": "setup", "cmd": "scan"})          # looking never moves anything: allowed
        assert note(op, "setup")["ok"]


def test_a_skill_camera_that_is_not_plugged_in_gets_a_black_picture(cfg):
    r = Robot(cfg, MockBase())
    r.cam_info = [{"key": "top", "present": True, "width": 640, "height": 480},
                  {"key": "right_wrist", "present": False, "width": 640, "height": 480}]
    fake, _ = r._fake_cams(["top", "right_wrist"])
    assert fake == {"right_wrist": (480, 640)}


class FakeBoard:
    """A servo board on the serial port: echo=True sends back every byte it gets (the new leader board, 14 Dec 2026)."""

    def __init__(self, echo):
        import types
        self.echo, self.buf, self.ser = echo, b"", types.SimpleNamespace(reset_input_buffer=lambda: None)

    def writePort(self, b):
        self.buf += bytes(b) if self.echo else b""

    def readPort(self, n):
        got, self.buf = self.buf[:n], self.buf[n:]
        return got


def test_setup_tool_spots_an_echoing_board():
    from robot_server import setup_tool
    assert setup_tool.echoes(FakeBoard(echo=True))
    assert not setup_tool.echoes(FakeBoard(echo=False))


def test_configure_refuses_an_echoing_board_and_writes_nothing(monkeypatch, capsys):
    import types
    from robot_server import setup_tool
    calls = []

    class Bus:
        def __init__(self, dev, baud):
            self.ph = FakeBoard(echo=True)

        def ping(self, sid):
            return 515                       # what the echo looked like: every ID "answers"

        def change_id(self, old, new):
            calls.append((old, new))

        def close(self):
            calls.append("close")

    monkeypatch.setitem(__import__("sys").modules, "so101_servo_tester", types.SimpleNamespace(Bus=Bus))
    monkeypatch.setattr(setup_tool, "Commands", lambda: None)
    assert setup_tool.main(["configure", "arm", "--board", "/dev/serial/by-id/new-leader"]) == 1
    out = capsys.readouterr()
    assert out.out.splitlines() == ['@SETUP {"ok": false, "msg": "ECHO"}']     # no "board", no "have", no "end"
    assert calls == ["close"]                                                  # no ID was changed
    assert "jumper caps" in out.err
