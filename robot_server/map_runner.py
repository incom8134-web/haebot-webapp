"""The page's "Live map" without a terminal: lidar + Gemini depth camera + so101_nav, view only.

robot.py starts this as the job "map", with ROS already set up. It only starts existing programs and looks after them:

  so101_nav   its launch file with drive:=false: the autonomous driving can never turn a wheel. With the wheel board
              (--wheels) its wheel program runs too, so a person drives (page, gamepad) and the map grows.
  Orbbec      the depth camera's ROS driver, depth only. A camera on USB 2 offers fewer pictures per second, so the
              speed follows the connection; a camera that is re-plugged or goes silent is started again.

Without the wheels nothing measures the robot's way, and the map needs one: "it stands still" is sent instead.

The page's colour picture comes from the same camera. When depth does not start next to it (two pictures can be too much
for one USB 2 connection), robot.py is asked to let the colour picture go until the map is switched off.

Lines that begin with "[map] " are read by robot.py (_map_line): "usb 480", "depth on", "colour off", "wheels off",
"fail LIDAR".
"""
from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

USB_DIR = os.environ.get("KIRO_USB_DEVICES", "/sys/bus/usb/devices")
ORBBEC = "2bc5"            # USB vendor number of the Gemini
NO_WHEELS = "/dev/no_wheel_board"
FAST, SLOW = [(848, 480, 15), (640, 400, 15)], [(848, 480, 10), (640, 400, 10), (424, 266, 10)]   # USB 3, USB 2
FIRST_S = 15.0             # a driver that shows no picture for this long after its start gets another try
SILENT_S = 6.0             # pictures came and then stopped for this long
LIDAR_S = 15.0             # no scan for this long: start so101_nav again, at most LIDAR_TRIES times
LIDAR_TRIES = 2


def say(*words) -> None:
    print("[map]", *words, flush=True)


def usb_speed(root: str = USB_DIR) -> int:
    """The Gemini's USB connection in Mbps: 480 = USB 2, 5000 or more = USB 3, 0 = not plugged in"""
    for f in Path(root).glob("*/idVendor"):
        try:
            if f.read_text().strip() == ORBBEC:
                return int(float((f.parent / "speed").read_text()))
        except (OSError, ValueError):
            continue
    return 0


def descendants(pid: int, proc: str = "/proc") -> list[int]:
    """Everything a program started, and what that started"""
    kids: dict[int, list[int]] = {}
    for f in Path(proc).glob("[0-9]*/stat"):
        try:
            kids.setdefault(int(f.read_text().rpartition(")")[2].split()[1]), []).append(int(f.parent.name))
        except (OSError, ValueError, IndexError):
            continue
    out, todo = [], [pid]
    while todo:
        new = kids.get(todo.pop(), [])
        out += new
        todo += new
    return out


class Launch:
    """One `ros2 launch` (or `ros2 run` with verb="run"). It stays in this program's process group, so stopping the job
    stops everything at once."""

    def __init__(self, *args: str, verb: str = "launch") -> None:
        self.proc = subprocess.Popen(["ros2", verb, *args], stdin=subprocess.DEVNULL)

    def alive(self) -> bool:
        return self.proc.poll() is None

    def stop(self, wait: float = 12.0, asked: bool = False) -> None:
        """Like Ctrl+C (`asked` = it already got that); what is still there after `wait` seconds is ended hard"""
        kids = descendants(self.proc.pid)
        if self.alive() and not asked:
            self.proc.send_signal(signal.SIGINT)
        try:
            self.proc.wait(wait)
        except subprocess.TimeoutExpired:
            kids = [self.proc.pid, *descendants(self.proc.pid), *kids]
        for p in kids:
            try:
                if os.getsid(p) == os.getsid(0):           # still one of ours, not a new program with an old number
                    os.kill(p, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass


class Camera:
    """Decides when the depth driver starts and stops. run(w, h, fps) starts it and returns its Launch."""

    def __init__(self, run, tell=say) -> None:
        self.run, self.tell = run, tell
        self.driver = None
        self.speed: int | None = None
        self.k = self.fails = 0            # which picture size, how many tries in a row brought no picture
        self.alone = False                 # the page's colour picture was asked to go
        self.t0 = self.next = 0.0          # start of the driver, time of the next try
        self.shown: bool | None = None

    def show(self, on: bool) -> None:
        if on != self.shown:
            self.shown = on
            self.tell("depth", "on" if on else "off")

    def drop(self, now: float, pause: float) -> None:
        if self.driver is not None:
            self.driver.stop()
        self.driver, self.next = None, now + pause
        self.show(False)

    def step(self, now: float, speed: int, last: float) -> None:
        """speed = USB connection now (0 = not plugged in), last = when the newest picture came"""
        if speed != self.speed:
            self.tell("usb", speed)
            again = self.speed is not None and (speed >= 5000) != (self.speed >= 5000) or not speed
            self.speed = speed
            if again:                      # another connection: other picture sizes
                self.k = self.fails = 0
                self.drop(now, 2.0)
                self.colour(True)
        if not speed:
            return
        if self.driver is None:
            if now >= self.next:
                sizes = FAST if speed >= 5000 else SLOW
                self.driver, self.t0 = self.run(*sizes[self.k % len(sizes)]), now
            return
        if last > self.t0 and now - last < SILENT_S:
            self.fails = 0
            self.show(True)
        elif not self.driver.alive() or now - max(self.t0 + FIRST_S - SILENT_S, last) > SILENT_S:
            if last <= self.t0:            # not one picture: first try without the colour picture, then smaller ones
                self.fails += 1
                self.k += self.alone
                self.colour(False)
            self.drop(now, min(2.0 + 3.0 * self.fails, 20.0))

    def colour(self, on: bool) -> None:
        if on == self.alone:
            self.alone = not on
            self.tell("colour", "on" if on else "off")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--wheels", default="", help="the wheel board; without it the robot is taken to stand still")
    ap.add_argument("--lidar", default="/dev/rplidar")
    ap.add_argument("--drive", action="store_true", help="autonomous driving may move the wheels (so101_nav drive:=true)")
    a = ap.parse_args()

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CameraInfo, LaserScan
    from tf2_ros import TransformBroadcaster

    end = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: end.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("live_map")
    seen = {"scan": 0.0, "picture": 0.0}
    here = lambda k: lambda _: seen.update({k: time.monotonic()})  # noqa: E731
    node.create_subscription(LaserScan, "/scan", here("scan"), qos_profile_sensor_data, raw=True)
    node.create_subscription(CameraInfo, "/camera/depth/camera_info", here("picture"), qos_profile_sensor_data, raw=True)
    tf, odom, still = TransformBroadcaster(node), node.create_publisher(Odometry, "/odom", 10), threading.Event()
    place = Odometry()                     # where the robot stands: the start, or where its wheel program ended
    place.header.frame_id, place.child_frame_id, place.pose.pose.orientation.w = "odom", "base_link", 1.0

    def where(o) -> None:
        if not still.is_set():
            place.pose.pose = o.pose.pose
    node.create_subscription(Odometry, "/odom", where, 10)

    def stand() -> None:
        """Instead of the wheels: the robot stands still"""
        if not still.is_set():
            return
        place.header.stamp = node.get_clock().now().to_msg()
        m, p = TransformStamped(), place.pose.pose
        m.header, m.child_frame_id, m.transform.rotation = place.header, "base_link", p.orientation
        m.transform.translation.x, m.transform.translation.y = p.position.x, p.position.y
        tf.sendTransform(m)
        odom.publish(place)
    node.create_timer(0.05, stand)

    def spin() -> None:
        try:
            rclpy.spin(node)
        except (ExternalShutdownException, RuntimeError):
            pass
    threading.Thread(target=spin, daemon=True).start()

    def nav() -> Launch:
        return Launch("so101_nav", "autonav.launch.py", f"drive:={str(a.drive).lower()}", "rviz:=false", "camera_driver:=false",
                      f"port:={a.wheels or NO_WHEELS}", f"lidar_port:={a.lidar}")

    # The camera node itself, not Orbbec's launch file: that one passes every setting, and the Gemini 336 refuses
    # "depth auto exposure priority" so the driver never started (24 Dec 2026). Here only what the map needs; every
    # stream the driver is not told about stays off. v4l2: the page's colour picture stays.
    camera = Camera(lambda w, h, fps: Launch(
        "orbbec_camera", "orbbec_camera_node", "--ros-args", "-r", "__ns:=/camera", "-r", "__node:=camera",
        "-p", "enable_depth:=true", "-p", "enable_color:=false", "-p", "enable_point_cloud:=false",
        "-p", f"depth_width:={w}", "-p", f"depth_height:={h}", "-p", f"depth_fps:={fps}", "-p", "uvc_backend:=v4l2", verb="run"))

    code, wheels, alone, tries = 0, None, 0, 0      # wheels: None = not known yet; alone = checks in a row without their program
    program, t0 = nav(), time.monotonic()
    try:
        while not end.wait(0.5):
            now = time.monotonic()
            camera.step(now, usb_speed(), seen["picture"])
            # wheels: does their program (still) tell where the robot is? If not, the robot stands still
            alone = 0 if node.count_publishers("/odom") > 1 else alone + 1             # 1 = only this program
            if not alone and wheels is not True:
                wheels = True
                still.clear()
                say("wheels on")
            elif wheels is not False and (not a.wheels or alone >= 6 and now - t0 > 12):
                wheels = False
                still.set()
                say("wheels off")
            if not program.alive():
                say("fail NAV")
                code = 1
                break
            if now - max(t0, seen["scan"]) > LIDAR_S:
                tries += 1
                if tries > LIDAR_TRIES or not os.path.exists(a.lidar):
                    say("fail LIDAR")
                    code = 1
                    break
                say("lidar again")
                program.stop()
                program, t0 = nav(), time.monotonic()
    finally:
        asked = end.is_set()                                  # Ctrl+C from robot.py went to the whole group
        for p in (camera.driver, program):
            if p is not None:
                p.stop(10.0, asked)
        rclpy.try_shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
