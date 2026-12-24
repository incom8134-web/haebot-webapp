"""The live map and the depth picture (robot_server/navmap.py), their view-only connections, and starting them from
the page (Robot.live_map)."""
import asyncio
import base64
import contextlib
import gc
import json
import math
import re
import struct
import subprocess
import threading
import time
from pathlib import Path

import pytest
from fastapi.testclient import TestClient
from starlette.requests import ClientDisconnect
from starlette.websockets import WebSocketDisconnect

from robot_server import navmap, robot as robot_mod
from robot_server.base import MockBase
from robot_server.config import Config
from robot_server.jobs import JobSpec
from robot_server.main import WatchedStream, create_app
from robot_server.robot import PORT, Robot

WEB = Path(__file__).resolve().parent.parent / "web"


def unpack_grid(text):
    return [{"u": -1, "f": 0, "t": 100}[k] for k, n in re.findall(r"([uft])([0-9A-Z]+)", text) for _ in range(int(n, 36))]


def unpack_columns(text):
    raw = base64.b64decode(text)
    return {(x, y): bits for x, y, bits in struct.iter_unpack("<hhI", raw)}


# ------------------------------------------------------------------ packing
def test_grid_runs_round_trip_and_stay_small():
    cells = [-1] * 5000 + [0] * 37 + [100] * 36 + [0] * 1296 + [100] + [-1]
    text = navmap.pack_grid(bytes(v & 255 for v in cells))
    assert unpack_grid(text) == cells
    assert len(text) < 30
    assert navmap.pack_grid(b"") == ""


def test_grid_values_between_free_and_taken():
    assert unpack_grid(navmap.pack_grid(bytes([0, 49, 50, 99, 255]))) == [0, 0, 100, 100, -1]


def test_points_become_columns_of_cubes():
    pytest.importorskip("numpy")
    pts = [(0.025, 0.025, 0.025), (0.03, 0.01, 0.075), (-0.025, -1.0 + 0.025, 1.225),   # negative cells, the top layer
           (0.025, 0.025, 1.30), (0.025, 0.025, -0.01), (float("nan"), 0, 0), (5000.0, 0, 0.1)]     # too high, below the floor, broken, far away
    text, n = navmap.pack_points(b"".join(struct.pack("<ffff", *p, 0) for p in pts), 16)
    assert unpack_columns(text) == {(0, 0): 0b11, (-1, -20): 1 << 24} and n == 2
    assert navmap.pack_points(b"", 16) == ("", 0)
    assert unpack_columns(navmap.pack_columns({(-3, 7): 5, (2, -2): 1 << 24})) == {(-3, 7): 5, (2, -2): 1 << 24}


# ----------------------------------------------------- texts of so101_nav
def test_status_texts_of_the_autonomous_driving():
    assert navmap.parse_status("라이다 10 Hz | depth 5 Hz | 장애물 2317 칸 | 계산 14+18+22+6 ms") == {"lidar_hz": 10, "depth_hz": 5}
    assert navmap.parse_status("라이다 0 Hz | depth 없음 | 장애물 3 칸")["depth_hz"] == 0
    assert navmap.parse_status("라이다 9 Hz | depth 끔 | 장애물 3 칸")["depth_hz"] is None


@pytest.mark.parametrize("text, mode, blocked", [
    ("비상정지", "estop", False), ("사람 조종", "manual", False), ("사람 조종: 장애물 앞이라 멈춤", "manual", True), ("대기", "idle", False),
    ("자율주행 꺼짐 (보기 전용)", "view", False), ("센서 끊김 -> 자율주행 정지", "sensor", False), ("RB 를 누르고 있으면 출발", "rb", False),
    ("자율주행", "auto", False), ("자율주행: 장애물 앞이라 멈춤", "auto", True), ("움직이는 물체를 먼저 보내는 중", "people", False)])
def test_mode_texts_of_the_drive_gate(text, mode, blocked):
    assert navmap.parse_mode(text) == {"mode": mode, "blocked": blocked}


def test_robot_size_comes_from_the_measured_file(tmp_path):
    f = tmp_path / "autonav_robot.yaml"
    assert navmap.read_robot(f) == navmap.ROBOT                  # not measured yet
    f.write_text("measured: true\nbody_front: 0.41   # nose\nbody_rear: 0.3\nbody_half_width: 0.25\nlaser_x: 0.2\n")
    assert navmap.read_robot(f) == {"front": 0.41, "rear": 0.3, "half": 0.25}


def test_the_launcher_is_found_before_it_talks(tmp_path):
    def program(pid, *argv):
        (tmp_path / str(pid)).mkdir()
        (tmp_path / str(pid) / "cmdline").write_bytes("\0".join(argv).encode() + b"\0")

    def found():
        return navmap.launcher_runs("/dev/so101_base", str(tmp_path))
    program(1, "nano", "/home/x/ros2_ws/src/so101_nav/README.md")
    program(2, "bash", "/home/x/run_autonav.sh", "--sim")
    program(3, "python3", "/opt/ros/jazzy/bin/ros2", "launch", "so101_nav", "autonav.launch.py", "drive:=true", "port:=/tmp/vhaebot_base")
    program(4, "python3", "/opt/ros/jazzy/bin/ros2", "launch", "so101_base", "base_bringup.launch.py")
    (tmp_path / "5").mkdir()                                     # a program that has just ended
    assert not found()
    program(6, "bash", "/home/x/ros2_ws/src/so101_nav/scripts/run_autonav.sh")
    assert found()
    (tmp_path / "6" / "cmdline").write_bytes(b"")
    assert not found()
    program(7, "python3", "/opt/ros/jazzy/bin/ros2", "launch", "so101_nav", "autonav.launch.py", "drive:=false", "rviz:=true")
    assert found()


def test_poses_add_up():
    x, y, th = navmap.compose((1.0, 2.0, math.pi / 2), (0.5, 0.0, 0.1))
    assert (round(x, 6), round(y, 6), round(th, 6)) == (1.0, 2.5, round(math.pi / 2 + 0.1, 6))


# ------------------------------------------------------------------- feed
def test_a_page_gets_only_what_is_new():
    f, a, b = navmap.Feed(), {}, {}
    f.put("pose", x=1)
    assert [json.loads(m)["t"] for m in f.fresh(a)] == ["pose", "info"]
    assert f.fresh(a) == []
    f.put("pose", x=1)                                           # the same again: nothing to send
    assert f.fresh(a) == []
    f.put("pose", x=2)
    assert [json.loads(m) for m in f.fresh(a)] == [{"t": "pose", "x": 2}]
    assert len(f.fresh(b)) == 2                                  # another page has its own memory


class Node:
    """Stands in for the ROS node: keeps the subscriptions, so a test can send messages"""

    def __init__(self):
        self.subs, self.timer = {}, None

    def create_subscription(self, kind, topic, fn, qos, **k):
        self.subs[topic] = fn
        return topic

    def destroy_subscription(self, topic):
        del self.subs[topic]

    def create_timer(self, period, fn):
        self.timer = fn

    def get_publishers_info_by_topic(self, topic):
        from rclpy.qos import ReliabilityPolicy
        return [type("P", (), {"qos_profile": type("Q", (), {"reliability": ReliabilityPolicy.RELIABLE})})] if self.camera else []

    camera = True


def ros_feed(tmp_path):
    pytest.importorskip("nav_msgs")
    pytest.importorskip("tf2_msgs")
    node = Node()
    return navmap.RosFeed(node, tmp_path / "none.yaml"), node


def test_map_topics_are_received_only_while_somebody_looks(tmp_path, monkeypatch):
    f, node = ros_feed(tmp_path)
    always = {"/surround/status", "/drive_gate/status", "/camera/depth/camera_info"}
    node.timer()
    assert set(node.subs) == always
    f.watch(+1)
    node.timer()
    assert set(node.subs) == always | {"/tf", "/tf_static", "/surround/world", "/surround/voxels", "/plan", "/scan_front"}
    f.watch(-1)
    node.timer()
    assert len(node.subs) == 9                                   # a page that comes back at once finds it still running
    monkeypatch.setattr(navmap, "UNWATCH_S", -1.0)
    f.put("grid", w=1)
    node.timer()
    assert set(node.subs) == always
    assert not any(json.loads(m)["t"] == "grid" for m in f.fresh({}))      # and the next page does not see the old map


def test_ros_messages_become_a_map_and_an_old_map_disappears(tmp_path, monkeypatch):
    f, node = ros_feed(tmp_path)
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from nav_msgs.msg import Path as Plan
    from sensor_msgs.msg import LaserScan, PointCloud2
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    def tf(parent, child, x, y, th, sec=5):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id, t.header.stamp.sec = parent, child, sec
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
        return t
    assert json.loads(f.fresh({})[0]) == {"t": "info", "on": False} and not f.alive()
    f.watch(+1)
    node.timer()
    node.subs["/surround/status"](String(data="라이다 10 Hz | depth 5 Hz | 장애물 7 칸"))
    node.subs["/drive_gate/status"](String(data="자율주행"))
    node.subs["/tf_static"](TFMessage(transforms=[tf("base_link", "laser_front", 0.2, 0.0, 0.0)]))
    node.subs["/tf"](TFMessage(transforms=[tf("map", "odom", 1, 0, math.pi / 2), tf("odom", "base_link", 0, 0, 0, sec=4), tf("odom", "base_link", 1, 0, 0, sec=5)]))
    g = OccupancyGrid()
    g.info.width, g.info.height, g.info.resolution, g.info.origin.position.x = 3, 2, 0.05, -1.5
    g.data = [-1, 0, 0, 0, 100, 100]
    node.subs["/surround/world"](g)
    node.subs["/surround/voxels"](PointCloud2(point_step=16, data=struct.pack("<ffff", 0.025, 0.025, 0.125, 0)))
    plan = Plan(poses=[PoseStamped() for _ in range(3)])
    plan.poses[-1].pose.position.x, plan.poses[-1].pose.orientation.w = 2.0, 1.0
    node.subs["/plan"](plan)
    s = LaserScan(angle_min=0.0, angle_increment=math.pi / 2, range_min=0.05, range_max=12.0, ranges=[2.0, float("inf"), 0.01])
    s.header.stamp.sec = 4                                       # taken while the robot still stood at the older place
    node.subs["/scan_front"](s)

    got = {m["t"]: m for m in map(json.loads, f.fresh({}))}
    assert f.alive() and got["info"]["on"] and got["info"]["ready"] and got["info"]["mode"] == "auto" and got["info"]["laser"][0] == 0.2
    assert (got["pose"]["x"], got["pose"]["y"], got["pose"]["th"]) == (1.0, 1.0, 1.571)
    assert unpack_grid(got["grid"]["cells"]) == [-1, 0, 0, 0, 100, 100] and got["grid"]["x0"] == -1.5
    assert unpack_columns(got["vox"]["cols"]) == {(0, 0): 0b100}
    assert got["path"]["xy"] == [0, 0, 0, 0, 200, 0]
    assert got["front"]["xy"] == [100, 220]                      # 0.2 + 2 m ahead of (1, 0) facing +y

    monkeypatch.setattr(navmap, "PLAN_S", 0.0)                   # no new plan: the goal is reached or cancelled
    time.sleep(0.01)
    assert json.loads(f.fresh({"info": 0})[-1])["xy"] == []
    monkeypatch.setattr(navmap, "ALIVE_S", 0.0)                  # so101_nav was stopped
    assert [json.loads(m) for m in f.fresh({})] == [{"t": "info", "on": False}]


def test_a_broken_message_never_ends_the_ros_thread(tmp_path, caplog):
    f, node = ros_feed(tmp_path)
    f.watch(+1)
    node.timer()
    for fn in node.subs.values():
        fn(object())                                             # nothing a callback expects: no error may come out
    assert caplog.text.count("Traceback") == 1                   # and the log is not flooded either


# ---------------------------------------------------------- depth picture
class Picture:
    """A ROS depth Image: 16UC1 in mm with some bytes of padding at the end of every row, as cameras send it"""
    encoding = "16UC1"

    def __init__(self, z, pad=4):
        self.height, self.width = z.shape
        self.step = self.width * 2 + pad
        self.data = b"".join(row.astype("<u2").tobytes() + b"\xff" * pad for row in z)


def room(h=480, w=848):
    np = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    z = np.full((h, w), 3000, np.uint16)
    z[:, :30] = 0                                                # never measured at the left edge
    return z


def test_depth_is_read_in_mm_from_both_kinds_of_pictures():
    np = pytest.importorskip("numpy")
    z = np.array([[0, 500], [1500, 65535]], np.uint16)
    assert (navmap.depth_mm(Picture(z)) == z).all()
    m = Picture(z)
    m.encoding, m.step, m.data = "32FC1", 8, np.array([[np.nan, 0.5], [1.5, np.inf]], np.float32).tobytes()
    assert navmap.depth_mm(m).tolist() == [[0, 500], [1500, 0]]


def test_the_nearest_thing_is_found_and_a_single_wrong_point_is_not():
    z = room()
    z[100, 700] = 200                                            # one point that is nothing
    z[240:300, 480:540] = 900
    x, y, mm = navmap.nearest(z)
    assert mm == 900 and 480 <= x < 540 and 240 <= y < 300
    assert navmap.nearest(z * 0) is None                         # the lens is covered: nothing is measured


def test_depth_picture_red_is_near_blue_is_far_black_is_unknown():
    import cv2
    import numpy as np
    z = room()
    z[:, 424:] = 400
    pic = cv2.imdecode(np.frombuffer(navmap.paint(z), np.uint8), 1)
    assert pic.shape == (362, 640, 3)                            # made smaller for the Wi-Fi
    b, g, r = pic[40, 600]
    assert r > 100 and b < 60 and g < 60
    b, g, r = pic[40, 200]
    assert b > 150 and r < 110
    assert pic[40, 8].max() < 30
    navmap.paint(z * 0)                                          # nothing measured at all: still a picture


def test_depth_pictures_are_painted_only_for_viewers(monkeypatch):
    monkeypatch.setattr(navmap, "DEPTH_FPS", 200.0)
    d, m = navmap.DepthView(), Picture(room())
    d.take(m)
    assert not d.wanted() and d._thread is None
    camera, end = threading.Thread(target=lambda: [d.take(m) for _ in iter(lambda: end.wait(0.02), True)]), threading.Event()
    camera.start()
    a, b = d.frames(), d.frames()
    d.attach()
    d.attach()
    assert next(a)[:2] == next(b)[:2] == next(a)[:2] == b"\xff\xd8"
    d.detach()
    d.detach()
    monkeypatch.setattr(d, "_left", -math.inf)                   # nobody has looked for a while
    for _ in range(40):
        time.sleep(0.05)
        if d._thread is None:
            break
    assert d._thread is None
    d.attach()                                                   # and a new viewer gets pictures again
    assert next(d.frames())[:2] == b"\xff\xd8"
    end.set()
    camera.join()
    d.detach()


def test_depth_topic_is_received_only_while_somebody_looks(tmp_path, monkeypatch):
    f, node = ros_feed(tmp_path)
    image = "/camera/depth/image_raw"
    node.timer()
    assert image not in node.subs and not f.depth.live()
    f.depth.attach()
    node.camera = False                                          # the driver does not run yet
    node.timer()
    assert image not in node.subs
    node.camera = True
    node.timer()
    assert image in node.subs
    node.subs["/camera/depth/camera_info"](b"")
    assert f.depth.live()
    f.depth.detach()
    monkeypatch.setattr(f.depth, "_left", -math.inf)
    node.timer()
    assert image not in node.subs
    monkeypatch.setattr(navmap, "DEPTH_S", -1.0)
    assert not f.depth.live()


# ------------------------------------------------------------- web server
def kinds(ws, n):
    return [ws.receive_json() for _ in range(n)]


def until(ws, want, tries=200):
    """The first message that `want` accepts"""
    for _ in range(tries):
        m = ws.receive_json()
        if want(m):
            return m
    raise AssertionError("never came")


def signed_in(client, pin="4321"):
    """The page's login (main's /api/login): the map and the cameras are only for a signed-in browser"""
    r = client.post("/api/login", json={"pin": pin}, headers={"origin": "http://testserver"})
    assert r.status_code == 200, r.text
    return client


def pretend_map(app):
    """Mock mode: the pretend map as if its button had been pressed"""
    app.state.data["nav"].running = lambda: True


def test_the_operator_switches_the_map_on_and_off_and_nobody_else():
    with TestClient(create_app(Config(pin="4321"), MockBase())) as client, signed_in(client).websocket_connect("/ws?name=Laptop") as op, \
            client.websocket_connect("/ws/map") as m:
        assert m.receive_json() == {"t": "info", "on": False}
        op.send_json({"t": "map", "on": True})
        assert until(op, lambda x: x["t"] == "note") == {"t": "note", "ok": False, "msg": "Take control first.", "about": "map"}
        op.send_json({"t": "take", "pin": "4321"})
        op.send_json({"t": "map", "on": True})
        assert until(op, lambda x: x["t"] == "note" and x["about"] == "map")["ok"]
        r = until(op, lambda x: x["t"] == "robot")
        assert r["map"]["on"] and r["map"]["fail"] is None
        assert until(op, lambda x: x["t"] == "state" and x["nav"])["depth"] is True
        assert until(m, lambda x: x["t"] == "grid")
        op.send_json({"t": "base", "on": True})                  # one program for lidar and wheels at a time
        assert until(op, lambda x: x["t"] == "note" and x["about"] == "base")["msg"] == "MAP_ON"
        op.send_json({"t": "map", "on": False})
        assert until(op, lambda x: x["t"] == "robot" and not x["map"]["on"])["map"]["fail"] is None
        assert until(m, lambda x: x["t"] == "info" and not x["on"])
        op.send_json({"t": "base", "on": True})
        assert until(op, lambda x: x["t"] == "note" and x["about"] == "base")["ok"]
        op.send_json({"t": "map", "on": True})
        assert until(op, lambda x: x["t"] == "note" and x["about"] == "map")["msg"] == "MAP_BASE_ON"
        op.send_json({"t": "base", "on": False})
        until(op, lambda x: x["t"] == "note" and x["about"] == "base")
        op.send_json({"t": "estop", "on": True})
        op.send_json({"t": "map", "on": True})
        assert until(op, lambda x: x["t"] == "note" and x["about"] == "map")["msg"] == "E-STOP is on."


def test_estop_leaves_the_map_on():
    """so101_nav stops the wheels itself and stays on; the server checks that they stand still"""
    app = create_app(Config(pin="4321"), MockBase())
    with TestClient(app):
        r = app.state.data["robot"]
        assert r.live_map(True, "test")[0]
        r.on_estop("test")
        assert r.jobs.running("map")


class Cam:
    """Counts its viewers"""

    def __init__(self):
        self.viewers = self.most = 0

    def attach(self):
        self.viewers += 1
        self.most = max(self.most, self.viewers)

    def detach(self):
        self.viewers -= 1

    def frames(self):
        while True:
            time.sleep(0.01)
            yield b"jpeg"


@pytest.mark.parametrize("spec, error", [("2.3", None), ("2.4", OSError)])       # both ways a server tells that the page has left
def test_a_viewer_is_counted_off_as_soon_as_the_page_leaves(spec, error):
    cam, sent = Cam(), []

    async def watch():
        gone = asyncio.Event()

        async def receive():
            await gone.wait()
            return {"type": "http.disconnect"}

        async def send(message):
            sent.append(message)
            if len(sent) == 5:
                gone.set()
                if error:
                    raise error
        with contextlib.suppress(ClientDisconnect):
            await asyncio.wait_for(WatchedStream(cam)({"type": "http", "asgi": {"spec_version": spec}}, receive, send), 3)
    gc.disable()                                                 # Python tidying up must not be what counts the viewer off
    try:
        asyncio.run(watch())
        assert cam.most == 1 and cam.viewers == 0 and b"jpeg" in sent[2]["body"]
    finally:
        gc.enable()


def test_depth_stream_is_a_moving_picture():
    pytest.importorskip("cv2")
    app = create_app(Config(pin="4321"), MockBase())
    with TestClient(app):
        pretend_map(app)
        d = app.state.data["nav"].depth
        assert d.live()
        d.attach()
        f = d.frames()
        a, b = next(f), next(f)
        d.detach()
        assert a[:2] == b[:2] == b"\xff\xd8" and a != b


def test_map_page_gets_the_map_and_cannot_control_anything():
    with TestClient(create_app(Config(pin="4321"), MockBase())) as client:
        app = client.app
        pretend_map(app)
        with signed_in(client).websocket_connect("/ws/map") as m, client.websocket_connect("/ws?name=Laptop") as op:
            got = {x["t"]: x for x in kinds(m, 6)}
            assert set(got) == {"info", "pose", "grid", "vox", "path", "front"} and got["info"]["on"]
            w, h = got["grid"]["w"], got["grid"]["h"]
            assert len(unpack_grid(got["grid"]["cells"])) == w * h
            for msg in ({"t": "estop", "on": True}, {"t": "take", "pin": "4321"}, {"t": "drive", "x": 1, "en": True}, {"t": "base", "on": True}):
                m.send_json(msg)
            m.send_text("not json")
            m.send_bytes(b"\x00\x01")
            time.sleep(0.4)
            s = next(x for x in iter(op.receive_json, None) if x["t"] == "state")
            assert s["nav"] is True and s["estop"] is False and s["operator"] is None and s["clients"] == 1
            assert app.state.data["nav"].watchers == 1
        time.sleep(0.4)
        assert app.state.data["nav"].watchers == 0               # the page left: the map topics are not needed any more


def test_a_quiet_map_still_says_that_it_is_connected():
    with TestClient(create_app(Config(pin="4321"), MockBase())) as client, signed_in(client).websocket_connect("/ws/map") as m:
        assert m.receive_json() == {"t": "info", "on": False}
        t0 = time.monotonic()
        assert m.receive_json() == {"t": "beat"} and time.monotonic() - t0 < 2


def test_another_web_site_cannot_read_the_map():
    with TestClient(create_app(Config(pin="4321"), MockBase())) as client:
        with pytest.raises(WebSocketDisconnect):
            with client.websocket_connect("/ws/map", headers={"origin": "http://evil.example"}) as m:
                m.receive_json()


def test_the_map_is_only_for_a_signed_in_page():
    with TestClient(create_app(Config(pin="4321"), MockBase())) as client:
        with pytest.raises(WebSocketDisconnect):
            with client.websocket_connect("/ws/map") as m:
                m.receive_json()
        with signed_in(client).websocket_connect("/ws/map") as m:
            assert m.receive_json() == {"t": "info", "on": False}


def test_a_broken_map_never_stops_the_control_server(monkeypatch):
    def broken(base):
        raise RuntimeError("no map today")
    monkeypatch.setattr(navmap, "MockFeed", broken)
    with TestClient(create_app(Config(pin="4321"), MockBase())) as client, signed_in(client).websocket_connect("/ws?name=Laptop") as op, \
            client.websocket_connect("/ws/map") as m:
        assert m.receive_json() == {"t": "info", "on": False}
        assert next(x for x in iter(op.receive_json, None) if x["t"] == "state")["nav"] is False


# --------------------------------------------- wheels while so101_nav has them
class Ros:
    name = "ros"

    def __init__(self, speeds):
        self.speeds = iter(speeds)
        self.last = None

    def odom(self):
        self.last = next(self.speeds, self.last)
        return self.last and {"x": 0, "y": 0, "th": 0, "vx": self.last, "vy": 0.0, "wz": 0.0} if self.last is not None else None


@pytest.fixture
def robot(tmp_path, monkeypatch):
    board = tmp_path / "board"
    board.write_text("")
    monkeypatch.setitem(PORT, "base", str(board))
    r = Robot(Config(pin="4321", backend="ros", so101_dir=str(tmp_path / "so101"), health_period=60, log_dir=str(tmp_path)), None)
    r.mock = False
    yield r
    r.close()


def test_no_second_wheel_program_while_the_autonomous_driving_runs(robot):
    spec = JobSpec(["sleep", "5"], frozenset({PORT["base"], "/dev/rplidar"}))
    robot.nav_alive = lambda: True
    assert robot._start("base", spec, "test") == (False, "WHEELS_IN_USE")
    assert robot._start("wizard", spec, "test") == (False, "WHEELS_IN_USE")        # the check wizard's wheel steps too
    assert robot._start("arm_right", JobSpec(["sleep", "5"], frozenset({PORT["right_follower"]})), "test")[0]     # arms do not mind
    robot.nav_alive = lambda: False
    with open(PORT["base"]) as f:                                # any other program that has the wheel board open
        p = subprocess.Popen(["sleep", "5"], stdin=f)
    try:
        assert robot._start("base", spec, "test") == (False, "WHEELS_IN_USE")
    finally:
        p.kill()
        p.wait()
    assert robot._start("base", spec, "test")[0]
    ok, msg = robot._start("wizard", spec, "test")
    assert not ok and msg.startswith("base is using")            # a program of this page: named as before


@pytest.fixture
def wheel_checks(monkeypatch):
    """Instead of opening the wheel board (wheel_stop.py): one wheel is found turning. Returns the list of these checks."""
    calls = []

    class Done:
        stdout = '{"ok": true, "turning": [7], "wheels": {}}'

    def run(cmd, **k):
        if cmd[1].endswith("wheel_stop.py"):
            calls.append(cmd)
        return Done()
    monkeypatch.setattr(robot_mod.subprocess, "run", run)
    return calls


def test_the_regular_servo_check_leaves_the_wheel_board_alone(robot, monkeypatch):
    skipped = []

    class Done:
        stdout = '{"boards": {"base": {"state": "busy", "by": "job"}}}'
    monkeypatch.setattr(robot_mod.subprocess, "run", lambda cmd, **k: skipped.append(cmd[-1]) or Done())
    monkeypatch.setattr(robot_mod, "launcher_runs", lambda port: True)            # started a second ago, does not talk yet
    assert robot._boards()["base"]["by"] == "so101_nav" and "base" in skipped[-1].split(",")
    assert robot._start("base", JobSpec(["sleep", "5"], frozenset({PORT["base"]})), "test") == (False, "WHEELS_IN_USE")
    monkeypatch.setattr(robot_mod, "launcher_runs", lambda port: False)
    robot._boards()
    assert "base" not in skipped[-1].split(",")


def test_estop_leaves_the_wheel_board_to_the_autonomous_driving_when_it_stops(robot, wheel_checks):
    robot.nav_alive = lambda: True
    robot.ros = Ros([0.2, 0.1, 0.004, 0.003, 0.001, 0.0001])
    assert robot._check_wheels() == "wheels checked: stopped (autonomous driving)" and wheel_checks == []


@pytest.mark.parametrize("speeds", [[0.2], []])                  # the wheels go on turning, or no speed comes in at all
def test_estop_switches_wheels_off_when_the_autonomous_driving_does_not_stop(robot, wheel_checks, speeds):
    robot.nav_alive = lambda: True
    robot.ros = Ros(speeds)
    t0 = time.monotonic()
    assert "were still turning: switched off" in robot._check_wheels() and len(wheel_checks) == 1
    assert time.monotonic() - t0 < 2.5


def test_estop_checks_the_wheel_board_as_before_without_the_autonomous_driving(robot, wheel_checks):
    robot.ros = Ros([0.0])
    assert "switched off" in robot._check_wheels() and len(wheel_checks) == 1


# ----------------------------------------------------- live map from the page
@pytest.fixture
def lidar(robot, tmp_path, monkeypatch):
    """A robot with a lidar and so101_nav installed; programs are only written down"""
    dev = tmp_path / "rplidar"
    dev.write_text("")
    exists = robot_mod.os.path.exists
    monkeypatch.setattr(robot_mod.os.path, "exists", lambda p: dev.exists() if str(p) == "/dev/rplidar" else exists(p))
    monkeypatch.setenv("HOME", str(tmp_path))
    (tmp_path / "ros2_ws/install/so101_nav").mkdir(parents=True)
    monkeypatch.setattr(robot_mod, "launcher_runs", lambda port: False)
    monkeypatch.setattr(robot_mod, "users", lambda dev: [])      # the real robot's lidar may be in use while the tests run
    robot.started = []
    start = robot.jobs.start

    def stand_in(name, spec):
        robot.started.append(spec.cmd[-1])
        spec.cmd = ["sleep", "5"]
        return start(name, spec)
    monkeypatch.setattr(robot.jobs, "start", stand_in)
    return dev


def test_live_map_starts_with_the_wheels_only_when_their_board_is_there(robot, lidar):
    assert robot.live_map(True, "test")[0]
    assert robot.started[-1].endswith(f'map_runner.py" --wheels {PORT["base"]}') and robot._nav_on()
    assert robot.base(True, "test") == (False, "MAP_ON")
    assert not robot.live_map(True, "test")[0]                   # it runs already
    assert robot.live_map(False, "test")[0] and not robot.map_view()["on"]
    Path(PORT["base"]).unlink()
    assert robot.live_map(True, "test")[0]
    assert robot.started[-1].endswith('map_runner.py"') and "--wheels" not in robot.started[-1]
    robot.nav_alive = lambda: True                               # it talks now, but it has no wheels
    assert not robot._nav_on() and robot.map_view()["board"] is False


def test_live_map_says_why_it_cannot_start(robot, lidar, tmp_path, monkeypatch):
    robot.nav_alive = lambda: True
    assert robot.live_map(True, "test") == (False, "MAP_THERE")  # started in a terminal
    robot.nav_alive = lambda: False
    monkeypatch.setattr(robot_mod, "users", lambda dev: [123] if dev == "/dev/rplidar" else [])
    assert robot.live_map(True, "test") == (False, "MAP_LIDAR_BUSY")
    monkeypatch.setattr(robot_mod, "users", lambda dev: [])
    lidar.unlink()
    assert robot.live_map(True, "test") == (False, "MAP_NO_LIDAR")
    lidar.write_text("")
    (tmp_path / "ros2_ws/install/so101_nav").rmdir()
    assert robot.live_map(True, "test") == (False, "MAP_NOT_INSTALLED")
    assert robot.started == []


def test_what_the_map_program_tells_reaches_the_page(robot, lidar):
    assert robot.map_view() == {"on": False, "s": 0, "usb": None, "depth": None, "wheels": None, "board": True, "fail": None,
                                "drive": False, "roam": {"on": False, "text": ""}, "setup": {"measured": False, "mask": False}}
    robot.live_map(True, "test")
    for line in ("[map] usb 480", "[map] depth on", "[map] wheels off", "[surround-7] something else", "[map] usb 5000"):
        robot._map_line(line)
    v = robot.map_view()
    assert (v["on"], v["usb"], v["depth"], v["wheels"], v["fail"]) == (True, 5000, True, False, None)
    robot._map_line("[map] fail LIDAR")
    robot.jobs.get("map").proc.kill()                            # it ended by itself
    robot.jobs.get("map").proc.wait()
    assert robot.map_view()["fail"] == "LIDAR"
    robot.live_map(True, "test")                                 # a new start forgets the old reason
    assert robot.map_view()["fail"] is None and robot.map_view()["usb"] is None
    robot.live_map(False, "test")
    assert robot.map_view()["fail"] is None                      # switched off on purpose


def test_auto_drive_needs_the_wheels_and_roam_needs_auto_drive(robot, lidar):
    assert robot.roam(True, "test") == (False, "ROAM_NO_DRIVE")              # no map at all
    assert robot.live_map(True, "test")[0] and not robot.map_view()["drive"]
    assert robot.roam(True, "test") == (False, "ROAM_NO_DRIVE")              # the map is view only
    robot.live_map(False, "test")
    assert robot.live_map(True, "test", drive=True)[0] and robot.started[-1].endswith(" --drive") and robot.map_view()["drive"]
    assert robot.roam(True, "test", area=20)[0] and robot.started[-1].endswith("roam --area 8.0")    # at most 8 m around
    robot._roam_line("[roam] 가는 중: (1.0, 0.5), 1.1 m")
    assert robot.map_view()["roam"] == {"on": True, "text": "가는 중: (1.0, 0.5), 1.1 m"}
    robot.live_map(False, "test")                                            # the map off ends roaming too
    assert not robot.jobs.running("roam") and not robot.map_view()["drive"]
    robot.nav_alive = lambda: True                               # so101_nav started in a terminal or the desktop GUI
    assert robot.map_view()["drive"] and robot.roam(True, "test")[0]
    robot.roam(False, "test")
    robot.nav_alive = lambda: False
    Path(PORT["base"]).unlink()
    assert robot.live_map(True, "test", drive=True) == (False, "MAP_NO_WHEELS")


def test_the_page_knows_what_auto_drive_still_needs(robot, tmp_path):
    cfg = tmp_path / "so101" / "config"
    cfg.mkdir(parents=True, exist_ok=True)
    assert robot.nav_setup() == {"measured": False, "mask": False}
    (cfg / "autonav_robot.yaml").write_text("# measured: true is set after measuring\nmeasured: false\n")
    (cfg / "lidar.env").write_text("LASER_YAW=1.17\nLIDAR_MASK=-180:0.23\n")
    assert robot.nav_setup() == {"measured": False, "mask": True}
    (cfg / "autonav_robot.yaml").write_text("measured: true   # 2026-12-24\n")
    assert robot.nav_setup() == {"measured": True, "mask": True}


def test_the_colour_picture_makes_room_for_the_depth_camera_and_comes_back(robot, lidar):
    said = []
    robot.jobs.holders["cam:top"] = (lambda: said.append("off"), lambda: said.append("on"))
    robot.live_map(True, "test")
    robot._map_line("[map] colour off")
    robot._map_line("[map] colour off")
    assert said == ["off"] and robot.jobs.busy(frozenset({"cam:top"})) == "map"          # a recording cannot start now
    robot._map_line("[map] colour on")                           # plugged into a faster port
    assert said == ["off", "on"] and not robot.jobs.busy(frozenset({"cam:top"}))
    robot._map_line("[map] colour off")
    robot.live_map(False, "test")
    for _ in range(40):
        if len(said) == 4:
            break
        time.sleep(0.05)
    assert said == ["off", "on", "off", "on"]                    # the map was switched off


# ------------------------------------------------------------------- page
def test_every_map_text_exists_in_both_languages():
    strings = (WEB / "i18n.js").read_text(encoding="utf-8")
    pages = "".join((WEB / f).read_text(encoding="utf-8") for f in ("navmap.js", "app.js", "index.html"))
    used = set(re.findall(r'"((?:nav|base|map|depth)\.[a-z0-9.]+)"', pages))
    used |= {f"nav.m.{m}" for _, m in navmap.MODES} | {"map.f.LIDAR", "map.f.NAV", "map.f.ERROR"}
    used -= {"nav.m.", "map.f."}
    assert {"nav.view", "base.inuse", "base.nav", "map.go", "depth.near"} <= used
    for key in sorted(used):
        assert strings.count(f'"{key}":') == 2, key


def test_page_loads_the_map_program_before_the_page_program():
    html = (WEB / "index.html").read_text(encoding="utf-8")
    assert html.index("i18n.js") < html.index("navmap.js") < html.index('"app.js"')
    assert 'id="navmap"' in html and 'data-view="map"' in html and 'data-view="depth"' in html and 'id="map-btn"' in html


def test_every_reason_of_the_server_has_a_text():
    js = (WEB / "app.js").read_text(encoding="utf-8")
    code = (WEB.parent / "robot_server" / "robot.py").read_text(encoding="utf-8")
    for reason in set(re.findall(r'"(MAP_[A-Z_]+)"', code)):
        assert f'"{reason}": "map.' in js, reason


def test_the_control_page_works_without_the_map_program():
    js = (WEB / "app.js").read_text(encoding="utf-8")
    assert re.search(r"try \{ navmap = new NavMap\(.*?\} catch", js, re.S)          # an old phone: the page must still connect and stop the robot
    assert js.index("renderRobot();\n  showNav(s);") > 0
