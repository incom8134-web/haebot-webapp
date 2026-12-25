"""Calibration maths for calibrate_arm.py (24 Dec 2026). Standard library only, so the tests run anywhere.

LeRobot calls 0 degrees the middle of a joint's saved range. Its calibration takes the "middle" from the pose the
user holds, so a joint held far from its real middle runs across the motor's 0/4095 seam and gets the useless
range 0..4095 (14 Dec and 24 Dec 2026, leader elbows). Here each joint is followed across the seam while it is
moved, and its zero is then set so the middle of the travelled arc reads 2047: no seam, whatever the held pose."""

STEPS = 4096
HALF = 2047
MAX_OFFSET = 2047               # Feetech Homing_Offset: sign and 11 bits


def follow(unwrapped: float, last: int, now: int) -> float:
    """One more reading of a joint: unwrapped position, so a step across 4095 -> 0 counts as +1, not -4095."""
    return unwrapped + ((now - last + STEPS // 2) % STEPS - STEPS // 2)


def centred(homing: int, lo: float, hi: float) -> tuple[int, int, int]:
    """(homing offset, range_min, range_max) so the middle of the arc lo..hi (unwrapped, read with `homing`)
    reads 2047. The motors read present = actual - homing, so a bigger offset reads smaller numbers."""
    width = hi - lo
    if width >= STEPS - 1:                                   # a full turn (only the wrist roll does that)
        return homing, 0, STEPS - 1
    shift = round((lo + hi) / 2 - HALF)
    h = homing + shift
    while h > MAX_OFFSET:
        h -= STEPS
    while h < -MAX_OFFSET:
        h += STEPS
    new_lo = round(lo) - shift
    return h, max(0, new_lo), min(STEPS - 1, new_lo + round(width))


# Degrees each joint travels end to end on the arms and leaders (25 Dec 2026: base 240, shoulder 215-222,
# elbow 195-198, wrist 171-178, gripper 111 on the leaders and 142 on the arms).
USUAL_DEG = {"shoulder_pan": 240, "shoulder_lift": 215, "elbow_flex": 195, "wrist_flex": 175, "gripper": 110}


def short_joints(lo: dict, hi: dict, part: float = 0.75) -> dict:
    """{joint: degrees travelled} for the joints that travelled less than 3/4 of the usual, so they were not
    moved to both ends. 25 Dec 2026: the left arm's base travelled 152 degrees instead of about 240 and then
    sat about 40 degrees to the side, the gripper 2 degrees and then hardly moved."""
    out = {}
    for j, usual in USUAL_DEG.items():
        if j in lo:
            deg = round((hi[j] - lo[j]) * 360 / STEPS)
            if deg < part * usual:
                out[j] = deg
    return out
