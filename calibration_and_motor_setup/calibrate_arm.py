#!/usr/bin/env python3
"""Arm calibration from a terminal (20 Dec 2026), with LeRobot 0.6.1's own functions.

  ~/lerobot-venv/bin/python ~/Desktop/kiro-webapp/calibration_and_motor_setup/calibrate_arm.py

It asks which part (right arm, left arm, right leader, left leader), then finds its board: unplug that board's
USB cable and plug it back in (like lerobot-find-port), and a board without a name gets the part's name.
Then what to do:
  1) check   compare the calibration stored in the motors with the calibration file. Writes nothing
  2) copy    the motors are already calibrated (for example on another computer): write the file from the
             motors. No hand moves
  3) new     calibrate by hand: hold the arm in the 90-degree middle pose, then move every joint to both ends
All 6 motors must answer first (set_motor_ids.py). Torque stays OFF the whole time: LeRobot's own
lerobot-calibrate switches it on at the end, and with old motor targets the arm can jump.
The old file is kept next to it as <part>.json.bak_<time> (arms: robots/so_follower, leaders: teleoperators/so_leader).
After a new calibration: teach the fold pose again (~/so101/arm_tuck.py --teach) and check the leader offsets.
"""
import glob
import os
import shutil
import sys
import time

if os.environ.pop("PYTHONPATH", None):              # ROS 2 paths must not leak into the LeRobot venv
    os.execv(sys.executable, [sys.executable] + sys.argv)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from find_board import find_by_unplug, name_board, names as fb_names  # noqa: E402
from lerobot.motors import MotorCalibration  # noqa: E402
from lerobot.motors.feetech import OperatingMode  # noqa: E402
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig  # noqa: E402
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig  # noqa: E402

FULL_TURN = "wrist_roll"        # LeRobot gives the wrist roll the full circle 0..4095
NARROW = 500                    # a joint that moved less than this (about 44 degrees) was not moved to both ends
PARTS = {"1": ("right_follower", "right arm"), "2": ("left_follower", "left arm"),
         "3": ("right_leader", "right leader"), "4": ("left_leader", "left leader")}


def ask(q):
    try:
        return input(q).strip().lower()
    except EOFError:
        sys.exit("\nStopped.")


def pick_port(role, part):
    """Unplug the part's board to find it (find_board.py); Ctrl+C or nothing unplugged: choose from a list.
    A board without a name gets the part's name, so the robot finds it later."""
    try:
        board = find_by_unplug(f"{part}'s")
    except KeyboardInterrupt:
        print()
        board = None
    if board:
        name = fb_names().get(os.path.realpath(board))
        if name and name != f"so101_{role}":            # another part's board: never touch it
            sys.exit(f"That board is {name}, not the {part}. Start again and unplug the {part}'s board.")
        if not name:
            print(f"This board has no name yet. The robot looks for the {part} at /dev/so101_{role}.")
            if ask(f"Name it the {part} now? (Enter = yes, n = no) ") != "n":
                name_board(role, board)
        return board
    boards = [p for p in sorted(glob.glob("/dev/serial/by-id/*")) if "1a86" in p]
    if not boards:
        sys.exit("No servo board found. Check its USB cable.")
    links = {os.path.realpath(p): os.path.basename(p) for p in glob.glob("/dev/so101_*")}
    print("\nServo boards:")
    for i, b in enumerate(boards, 1):
        serial = b.split("Serial_")[-1].split("-")[0]
        print(f"  {i}) serial ...{serial[-4:]}  {links.get(os.path.realpath(b), 'no name')}")
    while True:
        a = ask(f"Which board is the {part}? (1-{len(boards)}) ")
        if a.isdigit() and 1 <= int(a) <= len(boards):
            name = links.get(os.path.realpath(boards[int(a) - 1]))
            if name and name != f"so101_{role}":     # another part's board: never overwrite its calibration
                print(f"That board is {name}, not the {part}. Choose another one.")
                continue
            return boards[int(a) - 1]


def table(motors, file_cal):
    print(f"\n{'joint':<14} {'motors (offset, min, max)':<28} {'file (offset, min, max)':<28} same")
    for m, c in motors.items():
        a = (c.homing_offset, c.range_min, c.range_max)
        f = file_cal.get(m)
        b = (f.homing_offset, f.range_min, f.range_max) if f else None
        print(f"{m:<14} {str(a):<28} {str(b or 'no file'):<28} {'yes' if a == b else 'NO'}")


def calibrated(cal):
    """True when the motors hold real ranges (an uncalibrated motor has the full 0..4095)."""
    return all((c.range_min, c.range_max) != (0, 4095) for m, c in cal.items() if m != FULL_TURN)


def save(robot, cal):
    p = robot.calibration_fpath
    if p.is_file():
        bak = p.with_name(p.name + time.strftime(".bak_%Y%m%d_%H%M%S"))
        shutil.copy2(p, bak)
        print(f"Old file kept: {bak}")
    p.parent.mkdir(parents=True, exist_ok=True)
    robot.calibration = cal
    robot._save_calibration()
    print(f"Saved: {p}")


def new_calibration(robot, bus, before):
    bus.disable_torque()
    for m in bus.motors:
        bus.write("Operating_Mode", m, OperatingMode.POSITION.value)
    print("\nTorque is OFF. Hold the arm so it does not fall.")
    ask("Step 1: put the arm in the 90-degree MIDDLE pose: upper arm straight up, forearm straight forward,\n"
        "        wrist straight in line with the forearm, gripper half open. Hold it there and press Enter ")
    homing = bus.set_half_turn_homings()
    joints = [m for m in bus.motors if m != FULL_TURN]
    while True:
        print("\nStep 2: move each joint SLOWLY to both of its ends, one joint at a time (not the wrist roll).\n"
              "        The table shows MIN and MAX growing. Press Enter when every joint has been to both ends.")
        try:
            mins, maxes = bus.record_ranges_of_motion(joints)
        except ValueError as e:                     # a joint that never moved
            print(f"\n{e}")
            mins, maxes = None, None
        narrow = [m for m in joints if mins is None or maxes[m] - mins[m] < NARROW]
        if not narrow:
            break
        print(f"\nThese joints barely moved: {narrow}")
        a = ask("r = record the ends again, s = save anyway, q = stop and put the old calibration back: ")
        if a == "s" and mins is not None:
            break
        if a == "q":
            bus.write_calibration(before)
            print("Old calibration written back to the motors. Nothing saved.")
            return
    mins[FULL_TURN], maxes[FULL_TURN] = 0, 4095
    cal = {m: MotorCalibration(id=bus.motors[m].id, drive_mode=0, homing_offset=homing[m],
                               range_min=mins[m], range_max=maxes[m]) for m in bus.motors}
    bus.write_calibration(cal)
    pos = bus.sync_read("Present_Position", normalize=False)
    bus.sync_write("Goal_Position", pos, normalize=False)    # targets = where the arm is: no jump at the next start
    save(robot, cal)
    print("\njoint          min    max  width")
    for m, c in cal.items():
        print(f"{m:<14} {c.range_min:>4} {c.range_max:>6} {c.range_max - c.range_min:>6}")
    if isinstance(robot, SO101Follower):
        print("\nDone. Teach the fold pose again: ~/lerobot-venv/bin/python ~/so101/arm_tuck.py --teach --arm <side>")
    else:
        print("\nDone. Start Teleop again so it reads the new leader file.")


def main():
    print(__doc__.split("\n")[0])
    print("\nWhich part?\n  1) right arm\n  2) left arm\n  3) right leader arm\n  4) left leader arm")
    while (a := ask("Part (1/2/3/4): ")) not in PARTS:
        pass
    role, part = PARTS[a]
    port = pick_port(role, part)
    if role.endswith("_leader"):
        robot = SO101Leader(SO101LeaderConfig(port=port, id=role))
    else:
        robot = SO101Follower(SO101FollowerConfig(port=port, id=role))
    bus = robot.bus
    try:
        bus.connect()
    except Exception as e:  # noqa: BLE001
        sys.exit(f"\nNot all 6 motors answer on {port}:\n  {e}\nGive the motors their numbers first (set_motor_ids.py).")
    try:
        before = bus.read_calibration()
        table(before, robot.calibration)
        print(f"\nMotors: {'calibrated' if calibrated(before) else 'NOT calibrated (full 0..4095 ranges)'}."
              f"  File: {robot.calibration_fpath}")
        print("\nWhat now?\n  1) check only (done above)\n  2) copy the motors' calibration into the file\n"
              "  3) new calibration by hand")
        c = ask("Choice (1/2/3): ")
        if c == "2":
            if not calibrated(before) and ask("The motors are NOT calibrated. Copy anyway? (y/N) ") != "y":
                return 0
            save(robot, before)
        elif c == "3":
            new_calibration(robot, bus, before)
    finally:
        bus.disconnect(disable_torque=False)        # an arm that holds a pose keeps holding it
    return 0


if __name__ == "__main__":
    sys.exit(main())
