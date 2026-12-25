"""LeRobot 0.6.1 ignores a calibration's drive_mode (a joint whose motor counts the other way round) when it
works in degrees, which our arms do. The yellow leader's shoulder is such a joint (24 Nov 2026): it rests at
the top of its range while every other arm rests at the bottom, so the green arm was told "shoulder up" and
overloaded. apply() makes degrees honour drive_mode, for the leader (reading) and the follower (writing).
It changes nothing for joints with drive_mode 0, i.e. every other arm.

apply(args) also maps each leader's reading onto the arm it drives with that arm's entry in follow_offsets.json,
the same as copy mode (14 Dec 2026: the grey arm's wrist counts the other way round). The arm then gets its own
numbers, so datasets, playback and the fold / wave poses stay in the arm's own numbers.

apply(args) also refuses an arm or leader whose calibration cannot be right, before its port is opened
(refuse_broken_calibration), and tries a single motor read or write up to 3 times (retry_single).

Used by teleop_runner.py and record_runner.py, inside LeRobot's own Python."""
from __future__ import annotations

import json
from pathlib import Path

try:
    from robot_server.leadermath import JOINTS, cal_problems, follow_joint, leader_follows, load_offsets
except ImportError:  # started as a script inside LeRobot's Python: this folder is on sys.path
    from leadermath import JOINTS, cal_problems, follow_joint, leader_follows, load_offsets


TUNE = Path("~/.config/kiro-webapp/leader_tune.json").expanduser()


def load_tune(path: Path = TUNE) -> dict:
    """{port: {joint: (scale, offset)}} from {port: {joint: scale | {"scale": s, "offset": deg}}}: map a leader
    joint onto its follower when the two travel differently (24 Nov 2026: yellow leader's shoulder vs the green
    arm, measured in two poses, rest and straight up, by matching both arms)."""
    try:
        out = {}
        for port, joints in json.loads(path.read_text()).items():
            out[port] = {}
            for j, v in joints.items():
                out[port][j] = (float(v["scale"]), float(v.get("offset", 0.0))) if isinstance(v, dict) else (float(v), 0.0)
        return out
    except (OSError, ValueError, AttributeError, TypeError, KeyError):
        return {}


FOLLOWER_PORTS = ("robot.port", "robot.left_arm_config.port", "robot.right_arm_config.port")


def follower_ports(args: list) -> list[str]:
    """The follower arm ports of a lerobot-teleoperate / lerobot-record command line (one arm or two)."""
    kv = dict(a[2:].split("=", 1) for a in args if a.startswith("--") and "=" in a)
    return [kv[k] for k in FOLLOWER_PORTS if kv.get(k)]


def sync_targets(args: list, sync=None) -> None:
    """Every follower motor's target = where it is now, before LeRobot switches the arms on (servo_sync.py).
    LeRobot switches torque on with the target the motor still holds; after a recalibration (25 Dec 2026, all
    four parts) or a power cut that target points elsewhere and the arm swings there until the first leader
    pose arrives. The web server does this before its own Teleop; the old test hub did not. Stops the program
    when a motor does not answer."""
    ports = follower_ports(args)
    if not ports:
        return
    if sync is None:
        try:
            from robot_server.servo_sync import main as sync
        except ImportError:
            from servo_sync import main as sync
    try:
        failed = sync(ports) != 0
    except Exception as e:  # noqa: BLE001 - a port that cannot be opened (unplugged board)
        failed = f" ({e})"
    if failed:
        raise SystemExit("Arm motor targets could not be set to where the motors are (a motor did not answer"
                         f"{failed if isinstance(failed, str) else ''}). Nothing was switched on. Check the arm's "
                         "power and cables, then start again.")


def retry_single(bus_cls=None, tries: int = 3) -> None:
    """LeRobot reads or writes one motor register (torque on, lock, calibration) only once: a single lost reply
    stops Teleop or a recording. 25 Dec 2026: "Failed to write 'Lock' on id_=5 ... There is no status packet!"
    while the right arm was switched on, with all 6 motors fine right after (24 Dec the same on motor 3). Every
    such read or write is tried up to `tries` times; a write sends the same value again, which is harmless."""
    if bus_cls is None:
        try:
            from lerobot.motors.motors_bus import SerialMotorsBus as bus_cls
        except ImportError:
            return
    if getattr(bus_cls, "_kiro_retry", False) or not hasattr(bus_cls, "_read") or not hasattr(bus_cls, "_write"):
        return
    orig_read, orig_write = bus_cls._read, bus_cls._write

    def _read(self, *a, num_retry: int = 0, **kw):
        return orig_read(self, *a, num_retry=max(num_retry, tries - 1), **kw)

    def _write(self, *a, num_retry: int = 0, **kw):
        return orig_write(self, *a, num_retry=max(num_retry, tries - 1), **kw)

    bus_cls._read, bus_cls._write = _read, _write
    bus_cls._kiro_retry = True


def refuse_broken_calibration(classes: tuple | None = None) -> None:
    """An arm or leader whose calibration file cannot be right (leadermath.cal_problems) stops the program in
    connect(), before its port is opened, so nothing moves. 25 Dec 2026: lerobot-calibrate gave three wrists the
    whole 0..4095 circle and Teleop started the arms at wrong angles."""
    if classes is None:
        try:
            from lerobot.robots.so_follower.so_follower import SOFollower
            from lerobot.teleoperators.so_leader.so_leader import SOLeader
        except ImportError:  # another LeRobot build: run as before
            return
        classes = (SOFollower, SOLeader)
    for cls in classes:
        if getattr(cls, "_kiro_cal_check", False):
            continue

        def connect(self, *a, _orig=cls.connect, **kw):
            cal = {m: {"range_min": c.range_min, "range_max": c.range_max} for m, c in (self.calibration or {}).items()}
            bad = cal_problems(cal) if set(JOINTS) <= cal.keys() else []
            if bad:
                raise SystemExit(f"{self.id}: calibration cannot be right ({', '.join(bad)}: range of a few steps or "
                                 f"the whole circle) in {self.calibration_fpath}. Nothing moved. Calibrate it again: "
                                 "~/Desktop/kiro-webapp/calibration_and_motor_setup/calibrate_arm.py")
            return _orig(self, *a, **kw)

        cls.connect = connect
        cls._kiro_cal_check = True


def apply(args: list | None = None) -> None:
    """args: the lerobot-teleoperate / lerobot-record command line (which leader drives which arm)."""
    from lerobot.motors.motors_bus import MotorNormMode, SerialMotorsBus

    refuse_broken_calibration()
    retry_single()
    tune = load_tune()
    offsets = load_offsets()
    follow = {port: offsets[arm] for port, arm in leader_follows(args or []).items() if offsets.get(arm)}
    for port, joints in follow.items():
        print(f"leader {port} -> its arm's numbers: {joints} (follow_offsets.json)", flush=True)

    if getattr(SerialMotorsBus, "_kiro_drive_mode", False):
        return
    orig_norm, orig_unnorm = SerialMotorsBus._normalize, SerialMotorsBus._unnormalize

    def reversed_deg(bus, id_) -> bool:
        motor = bus._id_to_name(id_)
        cal = (bus.calibration or {}).get(motor)
        return bool(cal and cal.drive_mode and bus.motors[motor].norm_mode is MotorNormMode.DEGREES)

    def tuned(bus, id_) -> tuple[float, float]:
        motor = bus._id_to_name(id_)
        if bus.motors[motor].norm_mode is not MotorNormMode.DEGREES:
            return 1.0, 0.0
        return tune.get(str(getattr(bus, "port", "")), {}).get(motor, (1.0, 0.0))

    def followed(bus, id_, v: float) -> float:  # leaders are only read, so there is no way back in _unnormalize
        motor = bus._id_to_name(id_)
        d = follow.get(str(getattr(bus, "port", "")), {}).get(motor)
        if d is None or motor == "gripper" or bus.motors[motor].norm_mode is not MotorNormMode.DEGREES:
            return v
        return follow_joint(v, d)

    def _normalize(self, ids_values):
        out = {}
        for i, v in orig_norm(self, ids_values).items():
            sc, off = tuned(self, i)
            out[i] = followed(self, i, (-v if reversed_deg(self, i) else v) * sc + off)
        return out

    def _unnormalize(self, ids_values):
        back = {}
        for i, v in ids_values.items():
            sc, off = tuned(self, i)
            v = (v - off) / sc
            back[i] = -v if reversed_deg(self, i) else v
        return orig_unnorm(self, back)

    SerialMotorsBus._normalize, SerialMotorsBus._unnormalize = _normalize, _unnormalize
    SerialMotorsBus._kiro_drive_mode = True


def apply_rollout() -> None:
    """lerobot-rollout runs the whole picture pipeline (both cameras to the GPU, normalised) on EVERY step,
    but ACT looks at it only once per chunk (100 steps) and otherwise pops its planned queue. On the Jetson
    that wasted work held the loop at ~10 Hz instead of 30 (24 Nov 2026), so the arm moved 3x slower than
    it was trained. While the queue still has actions, pop it directly: the same actions, in the same order."""
    import torch
    from contextlib import nullcontext
    from lerobot.rollout.inference.sync import SyncInferenceEngine

    if getattr(SyncInferenceEngine, "_kiro_queue_skip", False):
        return
    orig = SyncInferenceEngine.get_action

    def get_action(self, obs_frame):
        policy = getattr(self, "_policy", None)
        queue = getattr(policy, "_action_queue", None)
        ensemble = getattr(getattr(policy, "config", None), "temporal_ensemble_coeff", None)
        if obs_frame is None or not queue or ensemble is not None:
            return orig(self, obs_frame)  # empty queue: the model plans the next chunk as usual
        try:
            amp = self._device.type == "cuda" and self._policy.config.use_amp
            with torch.inference_mode(), (torch.autocast(device_type=self._device.type) if amp else nullcontext()):
                item = queue[0]
                action = self._postprocessor(item.unsqueeze(0) if item.dim() == 1 else item)
            from lerobot.rollout.inference.sync import make_robot_action
            action_dict = make_robot_action(action.squeeze(0).cpu(), self._dataset_features)
            out = torch.tensor([action_dict[k] for k in self._ordered_action_keys])
            queue.popleft()  # only after the action was built: a failure leaves the queue for the normal step
            return out
        except Exception as e:  # noqa: BLE001 - a LeRobot build we do not recognise must still play
            if not getattr(self, "_kiro_skip_warned", False):
                print(f"@REC queue skip failed, normal step: {e}", flush=True)
                self._kiro_skip_warned = True
            return orig(self, obs_frame)

    SyncInferenceEngine.get_action = get_action
    SyncInferenceEngine._kiro_queue_skip = True


def apply_timing(every: float = 3.0) -> None:
    """Print, every few seconds, how long each part of a rollout step takes (cameras, motors, model):
    finds what holds the loop below 30 Hz. Log lines only; nothing else changes."""
    import time
    from collections import defaultdict
    from lerobot.cameras.opencv.camera_opencv import OpenCVCamera
    from lerobot.rollout.inference.sync import SyncInferenceEngine
    from lerobot.motors.motors_bus import SerialMotorsBus

    acc, n, t_last = defaultdict(float), defaultdict(int), [time.monotonic()]

    def timed(key, fn):
        def wrap(*a, **kw):
            t0 = time.monotonic()
            try:
                return fn(*a, **kw)
            finally:
                k = key(a[0]) if callable(key) else key
                acc[k] += time.monotonic() - t0
                n[k] += 1
                if time.monotonic() - t_last[0] > every:
                    t_last[0] = time.monotonic()
                    print("[timing] " + "  ".join(f"{k} {1000 * acc[k] / max(1, n[k]):.0f} ms x{n[k]}" for k in sorted(acc)), flush=True)
                    acc.clear(); n.clear()
        return wrap

    OpenCVCamera.async_read = timed(lambda cam: f"cam {cam.config.index_or_path}", OpenCVCamera.async_read)
    SerialMotorsBus.sync_read = timed("motors read", SerialMotorsBus.sync_read)
    SerialMotorsBus.sync_write = timed("motors write", SerialMotorsBus.sync_write)
    SyncInferenceEngine.get_action = timed("policy", SyncInferenceEngine.get_action)


def apply_fake_cams(spec: str) -> list[str]:
    """Cameras the model was trained with that are not plugged in get a black picture, so a model can run
    without them (the user's choice, 10 Dec 2026: the new robot has no hand cameras yet). spec is
    "key:HxW,key:HxW". The model sees nothing through those cameras; it is for trying a model, not for good runs."""
    import numpy as np
    from lerobot.robots.so_follower.so_follower import SOFollower

    fake = {}
    for part in filter(None, (spec or "").split(",")):
        key, _, size = part.partition(":")
        h, _, w = size.partition("x")
        fake[key.strip()] = (int(h or 480), int(w or 640), 3)
    if not fake:
        return []
    cams_ft = SOFollower._cameras_ft.fget
    get_obs = SOFollower.get_observation

    def _cameras_ft(self):
        return {**cams_ft(self), **fake}

    def get_observation(self):
        obs = get_obs(self)
        for k, shape in fake.items():
            obs.setdefault(k, np.zeros(shape, dtype=np.uint8))
        return obs

    SOFollower._cameras_ft = property(_cameras_ft)
    SOFollower.get_observation = get_observation
    return sorted(fake)
