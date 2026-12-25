"""calibration_and_motor_setup/calib_math.py: a joint's middle comes from its ends, never across the seam."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "calibration_and_motor_setup"))
from calib_math import cannot_save, centred, follow, odd_reading, wrong_travel  # noqa: E402


def test_a_step_across_4095_counts_as_a_small_step():
    assert follow(4090.0, 4090, 5) == 4101.0 and follow(10.0, 10, 4090) == -6.0 and follow(100.0, 100, 160) == 160.0


def test_an_arc_across_the_seam_is_centred_on_2047():
    """24 Dec 2026, left leader elbow: held far from its middle, it ran 2..4092 across the seam."""
    h, lo, hi = centred(-138, -2179.0, 26.0)       # the 14 Dec elbow, unwrapped
    assert abs((lo + hi) / 2 - 2047) <= 1 and hi - lo == 2205 and 0 < lo < hi < 4095
    assert h == -138 + 972                          # moved by the arc's middle: -1076 -> 2047 (mod 4096)


def test_an_arc_already_in_the_middle_keeps_its_zero():
    assert centred(100, 900.0, 3194.0) == (100, 900, 3194)


def test_the_offset_stays_in_the_motor_s_range():
    h, lo, hi = centred(2000, 3000.0, 4500.0)       # shift +1703 -> 3703 -> wraps to -393
    assert -2047 <= h <= 2047 and (h - 2000 - 1703) % 4096 == 0 and (lo, hi) == (1297, 2797)


def test_a_full_turn_keeps_the_whole_circle():
    assert centred(5, -100.0, 4100.0) == (5, 0, 4095)


def test_a_joint_not_moved_to_both_ends_is_found():
    """25 Dec 2026, left arm: base 705..2431 (152 deg, usually about 240) and gripper 2027..2047 (2 deg)."""
    lo = {"shoulder_pan": 705.0, "shoulder_lift": 823.0, "elbow_flex": 829.0, "wrist_flex": 23.0, "gripper": 2027.0}
    hi = {"shoulder_pan": 2431.0, "shoulder_lift": 3273.0, "elbow_flex": 3045.0, "wrist_flex": 2047.0, "gripper": 2047.0}
    assert wrong_travel(lo, hi) == {"shoulder_pan": 152, "gripper": 2}
    lo["shoulder_pan"], hi["shoulder_pan"], hi["gripper"] = 699.0, 3424.0, 3625.0   # the right arm's base, gripper
    assert wrong_travel(lo, hi) == {}
    lo["elbow_flex"], hi["elbow_flex"] = 1210.0, 2884.0                  # the left leader's elbow: 147 deg
    lo["shoulder_lift"], hi["shoulder_lift"] = -1000.0, 3100.0           # and its shoulder: a whole circle
    assert wrong_travel(lo, hi) == {"elbow_flex": 147, "shoulder_lift": 360}


def test_a_joint_that_did_not_move_cannot_be_saved_anyway():
    """25 Dec 2026: a left leader file was saved with every joint 0 degrees; Teleop refuses such a file."""
    assert cannot_save({"shoulder_pan": 0, "gripper": 2, "elbow_flex": 147, "shoulder_lift": 360}) == \
        ["shoulder_pan", "gripper", "shoulder_lift"]
    assert cannot_save({"shoulder_pan": 152}) == []                      # short, but may really end there


def test_one_wrong_reading_is_skipped_but_a_real_fast_move_counts():
    """25 Dec 2026: the left leader's shoulder jumped 138 degrees in one reading."""
    assert not odd_reading(2000, 2100, None)                             # a normal step
    assert not odd_reading(4090, 10, None)                               # across the seam: a small step
    assert odd_reading(2000, 3570, None)                                 # one wrong reading: skipped
    assert not odd_reading(2000, 2010, 3570)                             # the next one is back: goes on
    assert not odd_reading(2000, 3580, 3570)                             # the next one agrees: a real move
