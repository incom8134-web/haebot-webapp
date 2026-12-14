"""Leader arm maths shared by the server (leader arms on the laptop) and leader_relay.py (one leader on the
Jetson copied to both arms). Kept free of other imports so the relay starts fast."""
from __future__ import annotations

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]  # servo IDs 1..6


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
            s, o = (float(d.get("scale", 1.0)), float(d.get("offset", 0.0))) if isinstance(d, dict) else (1.0, float(d))
            out[j] = round((out[j] * s + o + 180.0) % 360.0 - 180.0, 2)
    return out


def pick_leader(arm: str, plugged: dict) -> str | None:
    """Which leader arm on the Jetson moves this arm ("right" or "left"): its own leader when it is plugged in
    (grey = right leader, yellow = left leader), else the other one. 14 Dec 2026: the user swaps the grey and
    yellow leaders on the same USB cable and wants whichever is plugged in to work. None: no leader plugged in.
    Copy mode (both arms copy ONE leader) asks for "right": the grey leader first."""
    other = "left" if arm == "right" else "right"
    return arm if plugged.get(arm) else other if plugged.get(other) else None
