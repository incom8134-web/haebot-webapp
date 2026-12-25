"""Calibration maths for calibrate_arm.py (24 Dec 2026). Standard library only, so the tests run anywhere.

LeRobot calls 0 degrees the middle of a joint's saved range. Its calibration takes the "middle" from the pose the
user holds, so a joint held far from its real middle runs across the motor's 0/4095 seam and gets the useless
range 0..4095 (14 Dec and 24 Dec 2026, leader elbows). Here each joint is followed across the seam while it is
moved, and its zero is then set so the middle of the travelled arc reads 2047: no seam, whatever the held pose."""

STEPS = 4096
HALF = 2047
MAX_OFFSET = 2047               # Feetech Homing_Offset: sign and 11 bits
JUMP = 300                      # steps between two readings (about 26 degrees in 0.06 s): faster than a hand moves


def seam_step(last: int, now: int) -> int:
    """The step from one reading to the next, the short way round: 4095 -> 0 is +1, not -4095."""
    return (now - last + STEPS // 2) % STEPS - STEPS // 2


def follow(unwrapped: float, last: int, now: int) -> float:
    """One more reading of a joint: unwrapped position, so a step across 4095 -> 0 counts as +1, not -4095."""
    return unwrapped + seam_step(last, now)


def odd_reading(last: int, now: int, pending: int | None) -> bool:
    """True: skip this reading. A reading far from the last one counts only when the next reading agrees with
    it (pending = the odd reading before). 25 Dec 2026: the left leader's shoulder jumped 138 degrees in one
    reading and the file got the whole circle."""
    return abs(seam_step(last, now)) > JUMP and (pending is None or abs(seam_step(pending, now)) > JUMP)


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


def cannot_save(wrong: dict) -> list:
    """Joints of wrong_travel() that Teleop would refuse (robot_server/leadermath.cal_problems: under 300 steps
    or over 4000), so "save anyway" is not offered. 25 Dec 2026: a left leader file was saved with 0 degrees."""
    return [j for j, deg in wrong.items() if not 300 <= deg * STEPS / 360 <= 4000]


def wrong_travel(lo: dict, hi: dict, part: float = 0.8) -> dict:
    """{joint: degrees travelled} for the joints that travelled less than 4/5 of the usual (not moved to both
    ends) or the whole circle (a wrong reading; no joint but the wrist roll turns that far). 25 Dec 2026: the
    left arm's base travelled 152 degrees instead of about 240 and then sat about 40 degrees to the side, the
    gripper 2 degrees and then hardly moved; the left leader's elbow 147 instead of about 195."""
    out = {}
    for j, usual in USUAL_DEG.items():
        if j in lo:
            deg = round((hi[j] - lo[j]) * 360 / STEPS)
            if deg < part * usual or deg >= 359:
                out[j] = deg
    return out
