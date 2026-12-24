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
