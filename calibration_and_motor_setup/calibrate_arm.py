#!/usr/bin/env python3
"""Arm calibration from a terminal (20 Dec 2026), with LeRobot 0.6.1's own functions.

  ~/lerobot-venv/bin/python ~/Desktop/kiro-webapp/calibration_and_motor_setup/calibrate_arm.py
  ~/lerobot-venv/bin/python ~/Desktop/kiro-webapp/calibration_and_motor_setup/calibrate_arm.py right_arm new
      (no menu: right_arm, left_arm, right_leader or left_leader; "new" = new calibration by hand)

It asks which part (right arm, left arm, right leader, left leader), then uses the board with that part's name
(/dev/so101_<part>). A board without a name is found by unplugging its USB cable and plugging it back in
(like lerobot-find-port), and gets the part's name.
Then what to do:
  1) check   compare the calibration stored in the motors with the calibration file. Writes nothing
  2) copy    the motors are already calibrated (for example on another computer): write the file from the
             motors. No hand moves
  3) new     calibrate by hand: hold the arm in the 90-degree middle pose, then move every joint to both ends
All 6 motors must answer first (set_motor_ids.py). Torque stays OFF the whole time: LeRobot's own
lerobot-calibrate switches it on at the end, and with old motor targets the arm can jump. Do not use
lerobot-calibrate: it takes each joint's middle from the held pose (25 Dec 2026: three wrists got the whole
circle and Teleop started the arms at wrong angles).
The old file is kept next to it as <part>.json.bak_<time> (arms: robots/so_follower, leaders: teleoperators/so_leader).
After a new calibration: teach the fold pose again (~/so101/arm_tuck.py --teach) and check the leader offsets.
"""
import glob
import os
import select
import shutil
import sys
import time

VENV_PY = os.path.expanduser("~/lerobot-venv/bin/python")
if not sys.prefix.endswith("lerobot-venv") and not sys.prefix.endswith("lerobot-venv-061") and os.path.exists(VENV_PY):
    os.environ.pop("PYTHONPATH", None)               # started with plain "python": go on in LeRobot's own Python
    os.execv(VENV_PY, [VENV_PY] + sys.argv)
if os.environ.pop("PYTHONPATH", None):              # ROS 2 paths must not leak into the LeRobot venv
    os.execv(sys.executable, [sys.executable] + sys.argv)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from calib_math import USUAL_DEG, cannot_save, centred, follow, odd_reading, wrong_travel  # noqa: E402
from find_board import find_by_unplug, name_board, names as fb_names, port_users  # noqa: E402
from lerobot.motors import MotorCalibration  # noqa: E402
from lerobot.motors.feetech import OperatingMode  # noqa: E402
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig  # noqa: E402
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig  # noqa: E402

FULL_TURN = "wrist_roll"        # LeRobot gives the wrist roll the full circle 0..4095
NAMES = {"shoulder_pan": "base", "shoulder_lift": "shoulder", "elbow_flex": "elbow", "wrist_flex": "wrist",
         "gripper": "gripper"}
PARTS = {"1": ("right_follower", "right arm"), "2": ("left_follower", "left arm"),
         "3": ("right_leader", "right leader"), "4": ("left_leader", "left leader")}


def ask(q):
    try:
        return input(q).strip().lower()
    except EOFError:
        sys.exit("\nStopped.")


def pick_port(role, part):
    """The board with the part's name; else unplug the part's board to find it (find_board.py), Ctrl+C or
    nothing unplugged: choose from a list. A board without a name gets the part's name, so the robot finds it later."""
    named = f"/dev/so101_{role}"
    if os.path.exists(named):                       # 25 Dec 2026: no unplugging when the board has its name
        print(f"The {part}'s board: {named}")
        return named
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


def record_ends(bus, joints):
    """Like LeRobot's record_ranges_of_motion, but each joint is followed across the 0/4095 seam (calib_math)."""
    last = bus.sync_read("Present_Position", joints, normalize=False, num_retry=5)
    u = {m: float(v) for m, v in last.items()}
    lo, hi = dict(u), dict(u)
    pending = dict.fromkeys(joints)                 # an odd reading waits for the next one to agree
    shown = None
    while True:
        pos = bus.sync_read("Present_Position", joints, normalize=False, num_retry=5)
        for m in joints:
            if odd_reading(last[m], pos[m], pending[m]):
                pending[m] = pos[m]
                continue
            pending[m] = None
            u[m] = follow(u[m], last[m], pos[m])
            last[m] = pos[m]
            lo[m], hi[m] = min(lo[m], u[m]), max(hi[m], u[m])
        line = "  ".join(f"{NAMES.get(m, m)} {round((hi[m] - lo[m]) * 360 / 4096):>3}deg" for m in joints)
        if line != shown:                           # one short line, rewritten in place
            print("\r  travelled: " + line + "   ", end="", flush=True)
            shown = line
        if select.select([sys.stdin], [], [], 0.05)[0]:
            sys.stdin.readline()
            print()
            return lo, hi


def new_calibration(robot, bus, before):
    if isinstance(robot, SO101Follower):
        ask("\nThe motors switch OFF now and the arm can fall. Hold the arm, then press Enter ")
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
              "        The numbers show how far each joint has travelled. Press Enter when every joint has been\n"
              "        to both ends. Its middle is found from the ends, so the pose in step 1 need not be exact.\n"
              "        Usually: " + ", ".join(f"{NAMES[m]} about {d}deg" for m, d in USUAL_DEG.items()))
        lo, hi = record_ends(bus, joints)
        wrong = wrong_travel(lo, hi)
        if not wrong:
            break
        print("\nThese joints did not go to both ends (or a wrong reading made them a whole circle): "
              + ", ".join(f"{NAMES[m]} {d}deg (usually about {USUAL_DEG[m]})" for m, d in wrong.items()))
        if cannot_save(wrong):                      # Teleop would refuse such a file: no "save anyway"
            a = ask("r = record the ends again (every joint), q = stop and put the old calibration back: ")
        else:
            a = ask("r = record the ends again (every joint), s = save anyway (only if that joint really cannot go\n"
                    "further), q = stop and put the old calibration back: ")
        if a == "s" and not cannot_save(wrong):
            break
        if a == "q":
            bus.write_calibration(before)
            bus.disable_torque()
            print("Old calibration written back to the motors. Nothing saved.")
            return
    cal = {}
    for m in bus.motors:
        h, a, b = (homing[m], 0, 4095) if m == FULL_TURN else centred(homing[m], lo[m], hi[m])
        cal[m] = MotorCalibration(id=bus.motors[m].id, drive_mode=0, homing_offset=h, range_min=a, range_max=b)
    bus.write_calibration(cal)
    # No new motor targets here: these motors switch torque ON with a new target and moved (24 Dec 2026).
    # Programs that switch an arm on sync the targets first (robot_server/servo_sync.py).
    bus.disable_torque()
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
    # calibrate_arm.py right_arm|left_arm|right_leader|left_leader [new]: no menu (24 Dec 2026)
    by_name = {v[1].replace(" leader", "_leader").replace(" arm", "_arm").replace(" ", "_"): k for k, v in PARTS.items()}
    a = by_name.get(sys.argv[1]) if len(sys.argv) > 1 else None
    if a is None:
        print("\nWhich part?\n  1) right arm\n  2) left arm\n  3) right leader arm\n  4) left leader arm")
        while (a := ask("Part (1/2/3/4): ")) not in PARTS:
            pass
    role, part = PARTS[a]
    port = pick_port(role, part)
    busy = port_users(port)
    if busy:                                        # two programs on one board read nothing useful
        sys.exit(f"\nAnother program is using the {part}'s board: "
                 + ", ".join(f"{what} (process {pid})" for pid, what in busy)
                 + "\nClose that window or stop Teleop first, then start again.")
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
        c = "3" if sys.argv[2:3] == ["new"] else ask("Choice (1/2/3): ")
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
