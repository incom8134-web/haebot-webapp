"""The program behind the page's "Start the map" (robot_server/map_runner.py): camera, USB speed, its own children."""
import os
import subprocess
import time

from robot_server import map_runner
from robot_server.map_runner import Camera


def plug(root, name, vendor, speed):
    d = root / name
    d.mkdir()
    (d / "idVendor").write_text(vendor + "\n")
    (d / "speed").write_text(speed + "\n")
    return d


def test_usb_speed_of_the_gemini_only(tmp_path):
    assert map_runner.usb_speed(str(tmp_path)) == 0
    plug(tmp_path, "1-2", "1e45", "480")                         # a webcam
    assert map_runner.usb_speed(str(tmp_path)) == 0
    d = plug(tmp_path, "real", "2bc5", "5000")
    (tmp_path / "2-1.1").symlink_to(d)                           # /sys/bus/usb/devices holds links
    assert map_runner.usb_speed(str(tmp_path)) == 5000
    (d / "speed").write_text("480")
    assert map_runner.usb_speed(str(tmp_path)) == 480
    (d / "speed").write_text("")                                 # just being unplugged
    assert map_runner.usb_speed(str(tmp_path)) == 0


class Driver:
    def __init__(self, size):
        self.size, self.on = size, True

    def alive(self):
        return self.on

    def stop(self):
        self.on = False


class Rig:
    """A camera on a pretend clock. works = the sizes that bring pictures"""

    def __init__(self, speed, works):
        self.t, self.speed, self.works, self.last = 100.0, speed, works, 0.0
        self.started, self.told = [], []
        self.cam = Camera(self.run, lambda *w: self.told.append(" ".join(map(str, w))))

    def run(self, *size):
        self.started.append(size)
        return Driver(size)

    def go(self, seconds):
        for _ in range(int(seconds * 2)):
            self.t += 0.5
            d = self.cam.driver
            if d and d.on and d.size in self.works and self.speed and self.t - self.cam.t0 > 3:
                self.last = self.t
            self.cam.step(self.t, self.speed, self.last)


def test_camera_speed_follows_the_usb_connection():
    r = Rig(480, {(848, 480, 10)})
    r.go(30)
    assert r.started == [(848, 480, 10)] and r.told == ["usb 480", "depth on"]
    r.speed = 0                                                  # the cable is pulled ...
    r.go(5)
    assert r.cam.driver is None and r.told[2:] == ["usb 0", "depth off"]
    r.speed, r.works = 5000, {(848, 480, 15)}                    # ... and goes into a fast port
    r.go(10)
    assert r.started[1:] == [(848, 480, 15)] and r.told[4:] == ["usb 5000", "depth on"]


def test_camera_tries_without_the_colour_picture_and_then_smaller():
    r = Rig(480, {(424, 266, 10)})
    r.go(150)
    assert r.started == [(848, 480, 10), (848, 480, 10), (640, 400, 10), (424, 266, 10)]
    assert r.told == ["usb 480", "colour off", "depth off", "depth on"]
    r.speed = 0
    r.go(2)
    r.speed, r.works = 5000, {(848, 480, 15)}
    r.go(10)
    assert r.told[4:] == ["usb 0", "depth off", "colour on", "usb 5000", "depth on"]     # a fast connection has room for both


def test_a_camera_that_goes_silent_is_started_again():
    r = Rig(5000, {(848, 480, 15)})
    r.go(30)
    r.works = set()
    r.go(9)
    assert r.told[-1] == "depth off"
    r.works = {(848, 480, 15)}
    r.go(60)
    assert r.told[-1] == "depth on" and set(r.started) <= set(map_runner.FAST) and len(r.started) <= 4


def test_a_driver_that_dies_at_once_is_not_started_too_often():
    r = Rig(5000, set())
    for _ in range(600):                                         # 5 minutes
        if r.cam.driver:
            r.cam.driver.on = False
        r.go(0.5)
    assert 10 < len(r.started) < 25


def test_no_camera_no_driver():
    r = Rig(0, set())
    r.go(60)
    assert r.started == [] and r.told == ["usb 0", "depth off"]


def test_everything_a_program_started_is_known():
    p = subprocess.Popen(["bash", "-c", "sleep 20 & bash -c 'sleep 20; true'"])
    try:
        for _ in range(50):
            time.sleep(0.05)
            kids = map_runner.descendants(p.pid)
            if len(kids) >= 3:
                break
        assert len(kids) == 3 and os.getpid() not in kids and p.pid not in kids
    finally:
        for k in [p.pid, *kids]:
            os.kill(k, 9)
        p.wait()
