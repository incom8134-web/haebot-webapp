"""Leader arm maths shared by the server (leader arms on the laptop), leader_relay.py (one leader on the
Jetson copied to both arms) and lerobot_patch.py (Teleop, Studio recording). Standard library only, so the relay
starts fast and LeRobot's Python can import it."""
from __future__ import annotations

import json
from pathlib import Path

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]  # servo IDs 1..6
OFFSETS = Path.home() / ".config/kiro-webapp/follow_offsets.json"  # per FOLLOWER arm: {"right": {"wrist_flex": {"scale": -1}}}


def cal_problems(cal: dict) -> list[str]:
    """Joints of an arm or leader calibration that cannot be right: a range of a few steps (the joint was not
    moved while calibrating; 24 Nov 2026: a leader's gripper had 6 steps), or a range across the whole 0..4095
    circle (the joint crossed the sensor's 0/4095 seam). Only the wrist roll turns a full circle.
    25 Dec 2026: LeRobot's own lerobot-calibrate took the middle from the held pose, three wrists got 0..4094 and
    the left arm's gripper 20 steps, so Teleop started the arms at wrong angles. cal: {joint: {range_min, range_max}}."""
    bad = []
    for j in JOINTS:
        width = cal[j]["range_max"] - cal[j]["range_min"]
        if j != "wrist_roll" and (width < 300 or width > 4000):
            bad.append(j)
    return bad


def leader_to_target(cal: dict, raw: list) -> dict:
    """Leader servo positions (raw ticks, IDs 1..6) -> twin_bridge target, the same maths as LeRobot
    (motors_bus._normalize): joints in degrees, 0 = middle of the calibrated range; gripper 0..100 %."""
    out = {}
    for i, j in enumerate(JOINTS):
        c, v = cal[j], float(raw[i])
        lo, hi = c["range_min"], c["range_max"]
        if j == "gripper":
            n = (min(hi, max(lo, v)) - lo) / (hi - lo) * 100.0
            out[j] = round(100.0 - n if c.get("drive_mode") else n, 2)
        else:  # drive_mode 1: the motor counts the other way round (yellow leader's shoulder)
            deg = (v - (lo + hi) / 2.0) * 360.0 / 4095.0
            out[j] = round(-deg if c.get("drive_mode") else deg, 2)
    return out


def apply_offsets(target: dict, offsets: dict) -> dict:
    """Shift some joints of one follower arm, in degrees, kept in -180..180 (no jump at the seam).
    Arms calibrated in different ways read the same pose with different numbers; the offset maps
    the leader's number to this arm's number for the same pose. The gripper is never shifted.
    A joint can also be turned round: {"scale": -1, "offset": d} (14 Dec 2026: the grey arm's wrist
    motor counts the other way round from the leaders and the black arm)."""
    out = dict(target)
    for j, d in offsets.items():
        if j in out and j != "gripper":
            out[j] = follow_joint(out[j], d)
    return out


def follow_joint(v: float, d) -> float:
    """One leader joint in degrees -> the follower arm's number for the same pose (see apply_offsets).
    d: degrees to add, or {"scale": s, "offset": deg}."""
    s, o = (float(d.get("scale", 1.0)), float(d.get("offset", 0.0))) if isinstance(d, dict) else (1.0, float(d))
    return round((v * s + o + 180.0) % 360.0 - 180.0, 2)


def load_offsets(path: Path = OFFSETS) -> dict:
    """follow_offsets.json: {arm: {joint: offset}}, per follower arm. Used by every path where a leader drives
    an arm (copy mode, laptop leaders, Teleop, Studio recording). Missing or broken file or entry: left out."""
    def ok(d) -> bool:
        try:
            follow_joint(0.0, d)
            return True
        except (TypeError, ValueError, AttributeError):
            return False
    try:
        data = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return {}
    if not isinstance(data, dict):
        return {}
    return {arm: {j: d for j, d in js.items() if ok(d)} for arm, js in data.items() if isinstance(js, dict)}


def leader_follows(args: list) -> dict:
    """{leader port: follower arm ("right" / "left")} from a lerobot-teleoperate / lerobot-record command line.
    One arm: --teleop.port drives the arm of --robot.id=<arm>_follower (also a swapped leader: yellow -> grey arm).
    Two arms: --teleop.left_arm_config.port drives the left arm, the right one the right arm."""
    kv = dict(a[2:].split("=", 1) for a in args if a.startswith("--") and "=" in a)
    out = {kv[f"teleop.{s}_arm_config.port"]: s for s in ("right", "left") if kv.get(f"teleop.{s}_arm_config.port")}
    arm = kv.get("robot.id", "").removesuffix("_follower")
    if kv.get("teleop.port") and arm in ("right", "left"):
        out[kv["teleop.port"]] = arm
    return out


def pick_leader(arm: str, plugged: dict) -> str | None:
    """Which leader arm on the Jetson moves this arm ("right" or "left"): its own leader when it is plugged in
    (grey = right leader, yellow = left leader), else the other one. 14 Dec 2026: the user swaps the grey and
    yellow leaders on the same USB cable and wants whichever is plugged in to work. None: no leader plugged in.
    Copy mode (both arms copy ONE leader) asks for "right": the grey leader first."""
    other = "left" if arm == "right" else "right"
    return arm if plugged.get(arm) else other if plugged.get(other) else None
