"""The live map of the autonomous driving (so101_nav) for the "Live map" view of the control page, and the picture of
the depth camera for its "Depth" view.

so101_nav builds a map of the room from the lidar and the Gemini depth camera. It is its own set of ROS programs,
started from the page (map_runner.py) or in a terminal (its run_autonav.sh). This file only listens to its topics and
packs them small for the browser (web/navmap.js, through the WebSocket /ws/map). Nothing here can move the robot. The
map and the depth pictures are received only while somebody looks at them, so they cost nothing otherwise.

Each kind of message is kept as one ready JSON text with a counter; a page gets what it has not seen yet:

  info   is so101_nav running, sensor rates, who drives, robot size, lidar position
  pose   robot on the map: x, y (m), th (rad)                                          10 per second
  grid   floor plan, 5 cm cells: unknown, free, taken (what the planner keeps away from)    2 per second
  vox    things in 3D: columns of 5 cm cubes                                                2 per second
  path   the planned way in cm, last point = the goal (empty = no goal)
  front  what the lidar sees now (front 180 degrees), on the map, in cm                     5 per second
"""
from __future__ import annotations

import base64
import collections
import json
import logging
import math
import re
import struct
import threading
import time
from pathlib import Path

from .base import MOCK_BOXES, MOCK_ROOM

log = logging.getLogger("kiro.navmap")

ALIVE_S = 3.0      # no status line of so101_nav for this long: it is off
PLAN_S = 4.0       # the planner repeats its plan every second while there is a goal; older = no goal any more
FRONT_S = 0.2      # at most 5 lidar pictures per second
UNWATCH_S = 10.0   # nobody looks for this long: stop receiving the map topics
CELL = 0.05        # m, cells and cubes of so101_nav
LAYERS = 25        # cubes on top of each other: 1.25 m
NEAR, FAR = 0.3, 4.0   # m, the ends of the depth picture's colours: red and blue
DEPTH_S = 2.0      # no picture from the depth camera for this long: it is off
DEPTH_FPS = 8.0
DEPTH_TOPIC = "/camera/depth"
ROBOT = {"front": 0.35, "rear": 0.25, "half": 0.28}   # m from the middle of the wheels, until the robot is measured
MAP_KINDS = ("pose", "grid", "vox", "path", "front")

# Start of the status line of so101_nav's drive_gate -> the page's words (web/i18n.js, nav.m.*). Order matters.
MODES = (("비상정지", "estop"), ("사람 조종", "manual"), ("대기", "idle"), ("자율주행 꺼짐", "view"), ("센서 끊김", "sensor"),
         ("RB", "rb"), ("움직이는 물체", "people"), ("자율주행", "auto"))

_KIND = bytes(ord("u") if v > 127 else ord("t") if v >= 50 else ord("f") for v in range(256))
_RUN = re.compile(rb"u+|f+|t+")
_DIGITS = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ"


# ------------------------------------------------------------------- packing
def pack_grid(cells: bytes) -> str:
    """OccupancyGrid cells (int8: -1 unknown, 0..100 taken) -> runs like 'u1Af7t2': u(nknown), f(ree) or t(aken)
    and how many cells in base 36. A room of 40 000 cells becomes about 1-3 kB."""
    kinds = bytes(cells).translate(_KIND)
    return "".join(chr(m.group()[0]) + _b36(len(m.group())) for m in _RUN.finditer(kinds))


def _b36(n: int) -> str:
    s = ""
    while True:
        n, r = divmod(n, 36)
        s = _DIGITS[r] + s
        if not n:
            return s


def pack_columns(cols: dict[tuple[int, int], int]) -> str:
    """{(cell x, cell y): taken 5 cm layers as bits, bit 0 = floor} -> base64 of int16 x, int16 y, uint32 bits"""
    return base64.b64encode(b"".join(struct.pack("<hhI", x, y, b) for (x, y), b in sorted(cols.items()))).decode()


def pack_points(data: bytes, step: int) -> tuple[str, int]:
    """Cube centres from a PointCloud2 (float32 x, y, z first in every `step` bytes) -> (columns as above, how many)"""
    import numpy as np
    a = np.frombuffer(data, np.float32).reshape(-1, step // 4)[:, :3]
    a = a[np.isfinite(a).all(1)]
    c = np.floor(a / CELL + 1e-3).astype(np.int64)
    c = c[(np.abs(c[:, :2]) < 32000).all(1) & (c[:, 2] >= 0) & (c[:, 2] < LAYERS)]
    if not len(c):
        return "", 0
    key = (c[:, 0] + 32768) << 16 | (c[:, 1] + 32768)
    o = np.argsort(key, kind="stable")
    key, bits = key[o], (1 << c[o, 2]).astype(np.uint32)
    first = np.r_[0, np.nonzero(np.diff(key))[0] + 1]
    out = np.zeros(len(first), np.dtype([("x", "<i2"), ("y", "<i2"), ("b", "<u4")]))
    out["x"], out["y"] = (key[first] >> 16) - 32768, (key[first] & 0xFFFF) - 32768
    out["b"] = np.bitwise_or.reduceat(bits, first)
    return base64.b64encode(out.tobytes()).decode(), len(out)


# ------------------------------------------------------------------- reading
def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b) -> tuple[float, float, float]:
    """Pose b (x, y, angle) given in frame a -> the same pose in the frame a is given in"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + b[0] * c - b[1] * s, a[1] + b[0] * s + b[1] * c, a[2] + b[2]


def parse_status(text: str) -> dict:
    """'라이다 10 Hz | depth 5 Hz | ...' -> rates. depth_hz None = the camera is switched off, 0 = no pictures come in"""
    lidar, depth = re.search(r"라이다 (\d+)", text), re.search(r"depth (\d+|끔|없음)", text)
    d = depth.group(1) if depth else "끔"
    return {"lidar_hz": int(lidar.group(1)) if lidar else 0, "depth_hz": None if d == "끔" else 0 if d == "없음" else int(d)}


def parse_mode(text: str) -> dict:
    """drive_gate's status line -> who drives, and whether an obstacle in the way holds the robot"""
    return {"mode": next((m for words, m in MODES if text.startswith(words)), "idle"), "blocked": "장애물" in text}


def read_robot(path: Path) -> dict:
    """Robot size from so101_nav's autonav_robot.yaml ('key: value  # comment' lines, so no YAML package is needed)"""
    out = dict(ROBOT)
    try:
        text = path.read_text(encoding="utf-8")
    except OSError:
        return out
    for key, name in (("body_front", "front"), ("body_rear", "rear"), ("body_half_width", "half")):
        m = re.search(rf"^{key}:\s*(\d+\.?\d*)", text, re.M)
        if m:
            out[name] = float(m.group(1))
    return out


def launcher_runs(port: str, proc: str = "/proc") -> bool:
    """so101_nav was started in a terminal with this wheel board, even if it does not talk yet: its wheel program must
    find the board free in the first seconds. Its practice mode (--sim) uses no real board and does not count."""
    for f in Path(proc).glob("[0-9]*/cmdline"):
        try:
            argv = f.read_bytes().decode(errors="replace").split("\0")
        except OSError:
            continue                                                      # that program has just ended
        script = any(a.endswith("run_autonav.sh") for a in argv[1:2]) and "--sim" not in argv
        launch = "launch" in argv and "autonav.launch.py" in argv and all(a == f"port:={port}" for a in argv if a.startswith("port:="))
        if script or launch:
            return True
    return False


# ------------------------------------------------------------- depth picture
def depth_mm(m):
    """A ROS depth Image -> millimetres (0 = not measured). The Gemini sends 16UC1, other cameras may send metres"""
    import numpy as np
    if m.encoding in ("16UC1", "mono16"):
        return np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width]
    z = np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width]
    return np.clip(np.nan_to_num(z, nan=0, posinf=0, neginf=0) * 1000, 0, 65535).astype(np.uint16)


def nearest(z):
    """(x, y, mm) of the nearest thing: the middle distance of a 12 x 12 field that is measured almost everywhere, so a
    single wrong point does not count. None = nothing measured"""
    import numpy as np
    h, w = z.shape[0] // 12, z.shape[1] // 12
    b = np.sort(z[:h * 12, :w * 12].reshape(h, 12, w, 12).transpose(0, 2, 1, 3).reshape(h, w, 144), 2)
    n = (b > 0).sum(2)
    mid = np.where(n > 100, np.take_along_axis(b, (143 - n // 2)[..., None], 2)[..., 0], 65535)
    j, i = np.unravel_index(np.argmin(mid), mid.shape)
    return None if mid[j, i] == 65535 else (int(i) * 12 + 6, int(j) * 12 + 6, int(mid[j, i]))


def paint(z) -> bytes:
    """Depth in mm -> JPEG: red = near, blue = far, black = not measured. A cross with the distance in the middle and a
    ring with the distance around the nearest thing"""
    import cv2
    import numpy as np
    if z.shape[1] > 640:
        z = cv2.resize(z, (640, round(z.shape[0] * 640 / z.shape[1])), interpolation=cv2.INTER_NEAREST)
    H, W = z.shape
    k = np.clip((z.astype(np.float32) - NEAR * 1000) * (235 / (FAR - NEAR) / 1000), 0, 235)
    pic = cv2.applyColorMap((255 - k).astype(np.uint8), cv2.COLORMAP_TURBO)
    pic[z == 0] = 0

    def label(x: int, y: int, mm: float) -> None:
        text = f"{mm / 1000:.2f} m" if mm else "-"
        x, y = min(max(x, 4), W - 104), min(max(y, 24), H - 8)
        for color, wide in (((0, 0, 0), 5), ((255, 255, 255), 2)):
            cv2.putText(pic, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, wide, cv2.LINE_AA)
    here = z[H // 2 - 4:H // 2 + 5, W // 2 - 4:W // 2 + 5]
    cv2.drawMarker(pic, (W // 2, H // 2), (255, 255, 255), cv2.MARKER_CROSS, 22, 1, cv2.LINE_AA)
    label(W // 2 + 14, H // 2 - 10, float(np.median(here[here > 0])) if (here > 0).any() else 0)
    near = nearest(z)
    if near:
        cv2.circle(pic, near[:2], 13, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.circle(pic, near[:2], 13, (255, 255, 255), 2, cv2.LINE_AA)
        label(near[0] + 18, near[1] + 7, near[2])
    return cv2.imencode(".jpg", pic, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()


class DepthView:
    """The depth camera's picture for /camera/depth.mjpg. Used like camera.Camera: one thread paints for all viewers,
    and only while there are any."""

    paused_by = None       # no program ever takes this picture away

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._new = None                       # the newest picture, not painted yet
        self._jpeg, self._seq = b"", 0
        self._thread: threading.Thread | None = None
        self._left = -math.inf
        self.viewers = 0
        self.last = -math.inf                  # when the camera last said something

    def live(self) -> bool:
        return time.monotonic() - self.last < DEPTH_S

    def wanted(self) -> bool:
        return self.viewers > 0 or time.monotonic() - self._left < 3.0

    def attach(self) -> None:
        with self._cond:
            self.viewers += 1
            if self._thread is None:
                self._thread = threading.Thread(target=self._work, name="depth", daemon=True)
                self._thread.start()

    def detach(self) -> None:
        with self._cond:
            self.viewers -= 1
            self._left = time.monotonic()

    def take(self, picture) -> None:
        """A new picture from ROS. An older one that is not painted yet is dropped"""
        with self._cond:
            self._new = picture
            self._cond.notify_all()

    def next_picture(self):
        """The newest depth in mm that is not painted yet, or None"""
        with self._cond:
            self._cond.wait_for(lambda: self._new is not None, 1.0)
            m, self._new = self._new, None
        return None if m is None else depth_mm(m)

    def _work(self) -> None:
        while True:
            with self._cond:                   # together with attach(): a new viewer always finds a painter
                if not self.wanted():
                    self._thread = None
                    return
            t = time.monotonic()
            try:
                z = self.next_picture()
                jpeg = None if z is None else paint(z)
            except Exception:  # noqa: BLE001 - one odd picture must not end the view
                log.exception("depth picture")
                jpeg = None
                time.sleep(1.0)
            if jpeg:
                with self._cond:
                    self._jpeg, self._seq = jpeg, self._seq + 1
                    self._cond.notify_all()
                time.sleep(max(0.0, 1.0 / DEPTH_FPS - (time.monotonic() - t)))

    def frames(self):
        """JPEGs as they come. Ends when none came for 5 s: the page asks again as soon as the camera is back"""
        seq = self._seq
        while True:
            with self._cond:
                if not self._cond.wait_for(lambda old=seq: self._seq != old, 5.0):
                    return
                seq, jpeg = self._seq, self._jpeg
            yield jpeg


class MockDepth(DepthView):
    """Mock mode: a floor, a far wall, and a box that comes and goes"""

    def __init__(self, on) -> None:
        super().__init__()
        self.live = on

    def next_picture(self):
        import numpy as np
        time.sleep(0.1)
        if not self.live():
            time.sleep(0.5)
            return None
        v, u = np.mgrid[0:362, 0:640]
        z = np.minimum(3600.0, 900.0 / np.maximum((v - 150) / 300.0, 1e-3))
        x, d = 330 + 170 * math.sin(time.monotonic() / 2), 1500 + 700 * math.cos(time.monotonic() / 3)
        z[(np.abs(u - x) < 90000 / d) & (v > 120) & (v < 150 + 270000 / d)] = d
        z[:, :14] = 0                          # the Gemini never measures its left edge
        return z.astype(np.uint16)


# --------------------------------------------------------------------- feeds
class Feed:
    """The latest message of each kind, ready to send, and how many pages are looking. This one stays empty (off)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._msgs: dict[str, tuple[int, str]] = {}
        self._n = 0
        self.watchers = 0
        self.depth = DepthView()

    def watch(self, change: int) -> None:
        with self._lock:
            self.watchers += change

    def put(self, kind: str, **values) -> None:
        text = json.dumps({"t": kind, **values}, separators=(",", ":"))
        with self._lock:
            old = self._msgs.get(kind)
            if old is None or old[1] != text:
                self._n += 1
                self._msgs[kind] = (self._n, text)

    def drop(self) -> None:
        """An old map must never look like a live one"""
        with self._lock:
            for k in MAP_KINDS:
                self._msgs.pop(k, None)

    def fresh(self, seen: dict[str, int]) -> list[str]:
        """What this page has not seen yet, oldest first; `seen` (kind -> counter) is updated"""
        self.refresh()
        with self._lock:
            new = sorted((n, k, text) for k, (n, text) in self._msgs.items() if seen.get(k) != n)
        for n, k, _ in new:
            seen[k] = n
        return [text for _, _, text in new]

    def refresh(self) -> None:
        self.put("info", on=False)

    def alive(self) -> bool:
        """so101_nav is running and talks"""
        return False


class RosFeed(Feed):
    """Listens on the web server's own ROS node, in its thread."""

    def __init__(self, node, robot_file: Path) -> None:
        super().__init__()
        from nav_msgs.msg import OccupancyGrid
        from nav_msgs.msg import Path as Plan
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage

        self._robot_file, self._robot, self._robot_t = robot_file, read_robot(robot_file), time.monotonic()
        self._status, self._mode = parse_status(""), parse_mode("")
        self._status_t = self._plan_t = self._front_t = self._looked = -math.inf
        self._laser = (0.20, 0.0, 0.15)                                   # lidar on the robot: x, y, height
        self._odom_in_map: tuple[float, float, float] | None = None
        self._robot_in_odom: collections.deque[tuple[float, tuple]] = collections.deque(maxlen=30)   # (time, pose)
        self._ready = False
        self._error_t = -math.inf
        latched = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._node, self._subs = node, []
        self._topics = [(kind, topic, self._safe(fn), qos) for kind, topic, fn, qos in (
            (TFMessage, "/tf", self._on_tf, 50), (TFMessage, "/tf_static", self._on_static, latched),
            (OccupancyGrid, "/surround/world", self._on_grid, latched), (PointCloud2, "/surround/voxels", self._on_vox, 1),
            (Plan, "/plan", self._on_plan, 1), (LaserScan, "/scan_front", self._on_front, qos_profile_sensor_data))]
        node.create_subscription(String, "/surround/status", self._safe(self._on_status), 10)
        node.create_subscription(String, "/drive_gate/status", self._safe(self._on_mode), 10)
        self._image, self._depth_sub = Image, None
        node.create_subscription(CameraInfo, DEPTH_TOPIC + "/camera_info", self._safe(self._on_camera), qos_profile_sensor_data, raw=True)
        node.create_timer(0.2, self._safe(self._sync))

    def _safe(self, fn):
        """An error in here must not end the ROS thread: the wheels, the lidar and E-STOP of this server use it too"""
        def on(*message) -> None:
            try:
                fn(*message)
            except Exception:  # noqa: BLE001
                if time.monotonic() - self._error_t > 10:
                    self._error_t = time.monotonic()
                    log.exception("live map")
        return on

    def _sync(self) -> None:
        """In the ROS thread: receive the map topics only while somebody looks"""
        now = time.monotonic()
        if self.watchers:
            self._looked = now
            if not self._subs:
                self._subs = [self._node.create_subscription(*s) for s in self._topics]
        elif self._subs and now - self._looked > UNWATCH_S:
            for s in self._subs:
                self._node.destroy_subscription(s)
            self._subs = []
            self.drop()
        if self.depth.wanted() and self._depth_sub is None:
            self._depth_sub = self._look_at_depth()
        elif not self.depth.wanted() and self._depth_sub is not None:
            self._node.destroy_subscription(self._depth_sub)
            self._depth_sub = None

    def _look_at_depth(self):
        """Big pictures only arrive whole when they are received the way the driver sends them"""
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        sent = self._node.get_publishers_info_by_topic(DEPTH_TOPIC + "/image_raw")
        if not sent:
            return None
        sure = all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in sent)
        return self._node.create_subscription(self._image, DEPTH_TOPIC + "/image_raw", self._safe(self.depth.take),
                                              QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE if sure else ReliabilityPolicy.BEST_EFFORT))

    def _on_camera(self, _) -> None:
        self.depth.last = time.monotonic()

    def drop(self) -> None:
        self._ready, self._odom_in_map = False, None
        self._robot_in_odom.clear()
        super().drop()

    # ---------------------------------------------------------- what arrives
    def _on_status(self, m) -> None:
        self._status, self._status_t = parse_status(m.data), time.monotonic()

    def _on_mode(self, m) -> None:
        self._mode = parse_mode(m.data)

    def _on_static(self, m) -> None:
        for t in m.transforms:
            if t.child_frame_id == "laser_front":
                p = t.transform.translation
                self._laser = (p.x, p.y, p.z)

    def _on_tf(self, m) -> None:
        for t in m.transforms:
            p = t.transform.translation
            pose = (p.x, p.y, yaw_of(t.transform.rotation))
            if (t.header.frame_id, t.child_frame_id) == ("map", "odom"):
                self._odom_in_map = pose
            elif (t.header.frame_id, t.child_frame_id) == ("odom", "base_link"):
                self._robot_in_odom.append((_seconds(t.header.stamp), pose))

    def _pose(self, at: float | None = None) -> tuple[float, float, float] | None:
        """The robot on the map, now or at the time `at` of a scan"""
        a, hist = self._odom_in_map, list(self._robot_in_odom)
        if a is None or not hist:
            return None
        return compose(a, hist[-1][1] if at is None else min(hist, key=lambda h: abs(h[0] - at))[1])

    def _on_grid(self, m) -> None:
        self._ready = True
        i = m.info
        self.put("grid", w=i.width, h=i.height, res=round(i.resolution, 4), x0=round(i.origin.position.x, 3),
                 y0=round(i.origin.position.y, 3), cells=pack_grid(m.data.tobytes()))

    def _on_vox(self, m) -> None:
        cols, n = pack_points(bytes(m.data), m.point_step)
        self.put("vox", n=n, cols=cols)

    def _on_plan(self, m) -> None:
        self._plan_t = time.monotonic()
        p = m.poses
        pts = [*p[:-1:max(1, len(p) // 120)], p[-1]] if p else []
        self.put("path", xy=[round(v * 100) for q in pts for v in (q.pose.position.x, q.pose.position.y)],
                 th=round(yaw_of(p[-1].pose.orientation), 2) if p else 0)

    def _on_front(self, m) -> None:
        now = time.monotonic()
        if now - self._front_t < FRONT_S:
            return
        pose = self._pose(_seconds(m.header.stamp))
        if pose is None:
            return
        self._front_t = now
        x, y, th = compose(pose, (self._laser[0], self._laser[1], 0.0))
        self.put("front", xy=[v for i, r in enumerate(m.ranges) if m.range_min < r < m.range_max
                              for a in (th + m.angle_min + i * m.angle_increment,)
                              for v in (round((x + r * math.cos(a)) * 100), round((y + r * math.sin(a)) * 100))])

    # ----------------------------------------------------------- what goes out
    def alive(self) -> bool:
        return time.monotonic() - self._status_t < ALIVE_S

    def refresh(self) -> None:
        now, on = time.monotonic(), self.alive()
        if now - self._robot_t > 5.0:                                     # the person may just have measured the robot
            self._robot, self._robot_t = read_robot(self._robot_file), now
        if not on:
            self.drop()
            self.put("info", on=False)
            return
        self.put("info", on=True, ready=self._ready, **self._status, **self._mode, robot=self._robot,
                 laser=[round(v, 3) for v in self._laser])
        pose = self._pose()
        if pose:
            self.put("pose", x=round(pose[0], 3), y=round(pose[1], 3), th=round(math.remainder(pose[2], math.tau), 3))
        if now - self._plan_t > PLAN_S:
            self.put("path", xy=[], th=0)


def _seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class MockFeed(Feed):
    """Mock mode: the pretend room of MockBase, with a low box and a table top added. There while running() says so"""

    def __init__(self, base) -> None:
        super().__init__()
        self._base = base
        self.running = lambda: True
        self.depth = MockDepth(self.alive)
        self._room()

    def _room(self) -> None:
        x0, y0, x1, y1 = MOCK_ROOM
        ox, oy = x0 - 1.0, y0 - 1.0
        w, h = round((x1 - x0 + 2.0) / CELL), round((y1 - y0 + 2.0) / CELL)
        things = [(*b, 0.0, 0.6) for b in MOCK_BOXES] + [(0.7, -1.2, 1.1, -0.8, 0.0, 0.10), (-1.4, 1.0, -0.6, 1.6, 0.70, 0.75)]
        cells, cols = bytearray(), {}
        for j in range(h):
            for i in range(w):
                x, y = ox + (i + 0.5) * CELL, oy + (j + 0.5) * CELL
                inside = x0 < x < x1 and y0 < y < y1
                wall = not inside and x0 - CELL < x < x1 + CELL and y0 - CELL < y < y1 + CELL
                here = [(b, t) for (a, c, d, e, b, t) in things if a <= x <= d and c <= y <= e]
                near = [1 for (a, c, d, e, *_) in things if a - 0.1 <= x <= d + 0.1 and c - 0.1 <= y <= e + 0.1]
                cells.append(100 if wall or near else 0 if inside else 255)
                bits = (1 << LAYERS) - 1 if wall else 0
                for b, t in here:
                    for k in range(round(b / CELL), round(t / CELL)):
                        bits |= 1 << k
                if bits:
                    cols[(math.floor(x / CELL), math.floor(y / CELL))] = bits
        self.put("grid", w=w, h=h, res=CELL, x0=round(ox, 3), y0=round(oy, 3), cells=pack_grid(bytes(cells)))
        self.put("vox", n=len(cols), cols=pack_columns(cols))
        self.put("path", xy=[], th=0)

    def alive(self) -> bool:
        return self.running()

    def refresh(self) -> None:
        if not self.alive():
            self.drop()
            self.put("info", on=False)
            return
        if "grid" not in self._msgs:
            self._room()
        o = self._base.odom()
        c, s, xy = math.cos(o["th"]), math.sin(o["th"]), self._base.scan(180)["xy"]
        self.put("info", on=True, ready=True, lidar_hz=10, depth_hz=5, mode="manual" if any(o[k] for k in ("vx", "vy", "wz")) else "idle",
                 blocked=False, robot=ROBOT, laser=[0.0, 0.0, 0.15])
        self.put("pose", x=o["x"], y=o["y"], th=o["th"])
        self.put("front", xy=[round(v) for i in range(0, len(xy), 2) if xy[i] > 0
                              for v in (o["x"] * 100 + xy[i] * c - xy[i + 1] * s, o["y"] * 100 + xy[i] * s + xy[i + 1] * c)])


def make_feed(base, so101_dir: str) -> Feed:
    """The feed for this robot base. The map is an extra: if it cannot start, the control server runs without it."""
    try:
        if base.name == "mock":
            return MockFeed(base)
        try:   # loading OpenCV can hold up every thread for seconds, the 20 Hz control loop too: do it before anything drives
            import cv2  # noqa: F401
        except ImportError:
            log.warning("no OpenCV: no camera and depth pictures")
        return RosFeed(base.node, Path(so101_dir).expanduser() / "config" / "autonav_robot.yaml")
    except Exception:  # noqa: BLE001
        log.exception("no live map")
        return Feed()
