"""Robot setup page: the pretend robot's flow, and the server's gates (engineer only, confirm, E-STOP)."""
import time

import pytest
from fastapi.testclient import TestClient

from robot_server import setup_logic as sl
from robot_server.base import MockBase
from robot_server.config import Config
from robot_server.main import confirm_action, create_app
from robot_server.robot import Robot
from robot_server.setup import RobotSetup


@pytest.fixture
def cfg(tmp_path, monkeypatch):
    monkeypatch.setattr(RobotSetup, "MOCK_LISTEN_S", 0.0)
    return Config(pin="4321", so101_dir=str(tmp_path / "so101"), policies_dir=str(tmp_path / "policies"), health_period=60)


def test_new_robot_flow_with_the_pretend_robot(cfg):
    r = Robot(cfg, MockBase())
    s = r.setup
    assert s.command("scan", {}, "t") == (True, "")
    kinds = sorted(b["kind"] for b in s.scan["boards"])
    assert kinds == ["arm", "arm", "new"]
    # an arm moved by hand gets the name
    assert s.command("find_arm", {"role": "right_follower"}, "t")[0]
    assert s.scan["roles"]["right_follower"]["state"] == "ok"
    assert any(b["role"] == "right_follower" for b in s.scan["boards"])
    # new wheel motors: one ID set (the pretend board then answers 7-10), then the four wheels by hand
    wheels = next(b for b in s.scan["boards"] if b["kind"] == "new")
    assert s.command("setid", {"dev": wheels["dev"], "id": 9}, "t")[0]
    assert next(b for b in s.scan["boards"] if b["dev"] == wheels["dev"])["kind"] == "wheels"
    for pos in ("fl", "fr", "rl", "rr"):
        assert s.command("find_wheel", {"pos": pos}, "t")[0], pos
    assert s.wheels != sl.WHEELS            # found as 7, 8, 9, 10: not the standard layout yet
    ok, msg = s.command("fix_wheels", {}, "t")
    assert ok, msg
    assert s.wheels == sl.WHEELS and s.last["data"]["changes"] == 4
    assert s.scan["roles"]["base"]["state"] == "ok"
    # a wrist camera by its picture, then forget what is not plugged in (the old robot)
    cam = next(c for c in s.scan["cameras"] if not c["top"])
    assert s.command("register", {"role": "cam_left_wrist", "dev": cam["dev"]}, "t")[0]
    assert s.command("forget", {}, "t")[0]
    assert "left_follower" in s.last["data"]["removed"]
    assert s.scan["roles"]["right_follower"]["state"] == "ok"   # plugged in: kept


def test_refusals(cfg):
    s = Robot(cfg, MockBase()).setup
    s.command("scan", {}, "t")
    assert s.command("find_arm", {"role": "base"}, "t") == (False, "BAD_ARGS")
    assert s.command("fix_wheels", {}, "t") == (False, "NO_WHEEL_BOARD")    # the wheel motors are all still ID 1
    assert s.command("jog", {"role": "right_follower"}, "t") == (False, "NOT_NAMED")
    assert s.command("nonsense", {}, "t") == (False, "BAD_ARGS")
    s._lock.acquire()
    try:
        assert s.command("scan", {}, "t") == (False, "SETUP_BUSY")     # one setup step at a time
    finally:
        s._lock.release()


def test_moves_and_writes_need_a_confirmation():
    for cmd in ("spin", "jog", "calibrate"):
        assert confirm_action({"t": "setup", "cmd": cmd}) == "setup:move"
    for cmd in ("setid", "fix_wheels", "forget"):
        assert confirm_action({"t": "setup", "cmd": cmd}) == "setup:write"
    for cmd in ("scan", "find_arm", "find_wheel", "register", "calib_next"):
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
        op.send_json({"t": "setup", "cmd": "scan"})          # looking never moves anything: allowed
        assert note(op, "setup")["ok"]
        time.sleep(0.1)


def test_save_wheels_names_the_board_without_finding_every_wheel(cfg):
    s = Robot(cfg, MockBase()).setup
    s.command("scan", {}, "t")
    wheels = next(b for b in s.scan["boards"] if b["kind"] == "new")
    s.command("setid", {"dev": wheels["dev"], "id": 9}, "t")      # the pretend board now answers 7-10
    ok, msg = s.command("fix_wheels", {}, "t")                    # "Save wheels" straight away
    assert ok, msg
    assert s.last["data"]["changes"] == 0                          # numbers kept: nobody turned the wheels
    assert s.scan["roles"]["base"]["state"] == "ok"


def test_a_repeated_wheel_id_clears_the_older_find(cfg):
    s = Robot(cfg, MockBase()).setup
    s.command("scan", {}, "t")
    dev = next(b for b in s.scan["boards"] if b["kind"] == "new")["dev"]
    s.command("setid", {"dev": dev, "id": 9}, "t")                 # the pretend board now answers 7-10
    answers = iter([{"ok": True, "dev": dev, "id": 9}, {"ok": True, "dev": dev, "id": 9}])
    s._listen = lambda: next(answers)
    assert s.command("find_wheel", {"pos": "fl"}, "t")[0]
    assert s.command("find_wheel", {"pos": "fr"}, "t")[0]         # the same motor again (robot on the floor)
    assert s.wheels == {"fr": 9}
    assert s.last["data"]["cleared"] == ["fl"]
