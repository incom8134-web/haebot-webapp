#!/usr/bin/env python3
"""Give servo motors their ID numbers, one motor at a time, from a terminal (20 Dec 2026).

  ~/lerobot-venv/bin/python ~/Desktop/kiro-webapp/calibration_and_motor_setup/set_motor_ids.py

It asks which part (right arm, left arm, right leader, left leader, wheels), then finds its board: unplug the board's USB cable and plug it
back in (like lerobot-find-port). Then it asks for each motor in turn:
plug in that motor's cable, the script sees the new motor and writes its number at once.
New motors from the factory all have ID 1. Two motors on one ID answer over each other, so only ONE new
motor may be plugged in at a time. Motors that already have their number are kept.
Nothing moves: torque is switched off when an ID is written.

  Arm and leader arm:  6 gripper, 5 wrist roll, 4 wrist flex, 3 elbow, 2 shoulder lift, 1 shoulder pan (ID 1 last)
  Wheels: right front 10, right back 8, left front 9, left back 7

While it waits for a motor: type s + Enter = skip this motor, q + Enter = stop.
"""
import glob
import os
import select
import signal
import sys
import time

VENV_PY = os.path.expanduser("~/lerobot-venv/bin/python")
if not sys.prefix.endswith("lerobot-venv") and not sys.prefix.endswith("lerobot-venv-061") and os.path.exists(VENV_PY):
    os.environ.pop("PYTHONPATH", None)               # started with plain "python": go on in LeRobot's own Python
    os.execv(VENV_PY, [VENV_PY] + sys.argv)
if os.environ.pop("PYTHONPATH", None):              # ROS 2 paths must not leak into the LeRobot venv
    os.execv(sys.executable, [sys.executable] + sys.argv)
sys.path.insert(0, os.path.expanduser(os.environ.get("KIRO_SO101_DIR", "~/so101")))
from so101_servo_tester import Bus  # noqa: E402  (old servo tester in ~/so101: lerobot's ID-change order)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from find_board import find_by_unplug, name_board  # noqa: E402

BAUD = 1_000_000
ADDR_POS = 56
PARK_ID = 21            # an arm's motor 1 waits here while new motors (all ID 1) are plugged in
SCAN = list(range(0, 22))
PARTS = {
    "1": ("right arm", "arm", [("gripper", 6), ("wrist roll", 5), ("wrist flex", 4), ("elbow", 3),
                               ("shoulder lift", 2), ("shoulder pan (base)", 1)]),
    "2": ("left arm", "arm", [("gripper", 6), ("wrist roll", 5), ("wrist flex", 4), ("elbow", 3),
                              ("shoulder lift", 2), ("shoulder pan (base)", 1)]),
    "3": ("right leader", "arm", [("gripper", 6), ("wrist roll", 5), ("wrist flex", 4), ("elbow", 3),
                                  ("shoulder lift", 2), ("shoulder pan (base)", 1)]),
    "4": ("left leader", "arm", [("gripper", 6), ("wrist roll", 5), ("wrist flex", 4), ("elbow", 3),
                                 ("shoulder lift", 2), ("shoulder pan (base)", 1)]),
    "5": ("wheels", "wheels", [("right front", 10), ("right back", 8), ("left front", 9), ("left back", 7)]),
}
ROLES = {"right arm": "right_follower", "left arm": "left_follower", "right leader": "right_leader",
         "left leader": "left_leader", "wheels": "base"}


def ask(q):
    try:
        return input(q).strip().lower()
    except EOFError:
        sys.exit("\nStopped.")


def typed():
    """A line typed while waiting (s / q), without blocking."""
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.readline().strip().lower()
    return None


def names():
    """Board -> its so101 name (/dev/so101_*), if it has one."""
    out = {}
    for link in glob.glob("/dev/so101_*"):
        out[os.path.realpath(link)] = os.path.basename(link)
    return out


def pick_board(part="", role=""):
    """Unplug the part's board to find it (find_board.py); Ctrl+C or nothing unplugged: choose from a list."""
    try:
        board = find_by_unplug(part) if part else None
    except KeyboardInterrupt:
        print()
        board = None
    if board:
        name = names().get(os.path.realpath(board))
        if role and name and name != f"so101_{role}":
            sys.exit(f"That board is {name}, not the {part}. Start again and unplug the {part} board.")
        if role and not name and ask(f"This board has no name yet. Name it the {part} now? (Enter = yes, n = no) ") != "n":
            name_board(role, board)
        return board
    boards = [p for p in sorted(glob.glob("/dev/serial/by-id/*")) if "1a86" in p]
    if not boards:
        sys.exit("No servo board found. Check its USB cable (use a port on the Jetson if the hub fails).")
    nm = names()
    print("\nServo boards:")
    for i, b in enumerate(boards, 1):
        try:
            bus = Bus(b, BAUD)
            ids = [s for s in SCAN if bus.ping(s) is not None]
            bus.close()
        except OSError as e:
            ids = f"cannot open ({e})"
        serial = b.split("Serial_")[-1].split("-")[0]
        print(f"  {i}) serial ...{serial[-4:]}  {nm.get(os.path.realpath(b), 'no name')}  motors now: {ids}")
    if len(boards) == 1:
        ask("Only one board. Press Enter to use it. ")
        return boards[0]
    while True:
        a = ask(f"Which board? (1-{len(boards)}) ")
        if a.isdigit() and 1 <= int(a) <= len(boards):
            return boards[int(a) - 1]


def _stop(*_):
    raise KeyboardInterrupt


def main():
    signal.signal(signal.SIGHUP, _stop)                     # window closed: still put motor 1 back on ID 1
    signal.signal(signal.SIGTERM, _stop)
    print(__doc__.split("\n\n")[0].split("\n")[0])
    print("\nWhich part?\n  1) right arm\n  2) left arm\n  3) right leader arm\n  4) left leader arm\n  5) wheels")
    while (p := ask("Part (1/2/3/4/5): ")) not in PARTS:
        pass
    part, kind, order = PARTS[p]
    dev = pick_board(part, ROLES[part])
    bus = Bus(dev, BAUD)
    ping = lambda: {i for i in SCAN if bus.ping(i) is not None}  # noqa: E731
    clean = lambda i: sum(bus.pk.read2ByteTxRx(bus.ph, i, ADDR_POS)[1] == bus.OK for _ in range(10))  # noqa: E731
    parked = False
    try:
        known = ping()
        bad = [i for i in known if clean(i) < 9]
        print(f"\n{part}: motors already on the board: {sorted(known) or 'none'}")
        if bad:
            print(f"ID {bad} reads badly: several motors share that number. Unplug motors until only one of them"
                  " is connected, then start again.")
            return 1
        targets = [t for _, t in order]
        if kind == "wheels":
            known &= set(targets)                           # e.g. a wheel still on factory ID 1 = the next new motor
        if kind == "arm" and (1 in known or PARK_ID in known) and any(t not in known for t in targets):
            sid = 1 if 1 in known else PARK_ID              # 21 = left waiting by a stopped run
            a = ask(f"A motor with ID {sid} is connected. Is it the BASE motor (shoulder pan)?\n"
                    "  y = yes, it keeps ID 1 / n = no, it is the next motor asked below: ")
            if a == "y":
                if sid == 1:
                    bus.change_id(1, PARK_ID)               # waits on 21: new motors also arrive as ID 1
                parked, known = True, (known - {1}) | {PARK_ID}
            else:
                known.discard(sid)                          # counts as the next new motor
        for name, tgt in order:
            if tgt in known or (tgt == 1 and parked):
                print(f"  {name}: already ID {tgt}, kept")
                continue
            print(f"\n>> Plug in ONLY the {name} motor now (gets ID {tgt}).   s = skip, q = stop")
            warned = None
            while True:
                c = typed()
                if c == "q":
                    raise KeyboardInterrupt
                if c == "s":
                    print(f"  {name}: skipped")
                    break
                time.sleep(0.4)
                new = ping() - known
                if not new:
                    continue
                time.sleep(0.5)                             # a just-plugged motor powers up
                new = ping() - known
                msg = None
                if len(new) > 1:
                    msg = f"More than one new motor {sorted(new)}. Unplug the last one."
                elif new:
                    old = next(iter(new))
                    if clean(old) >= 9:
                        if old != tgt and bus.change_id(old, tgt) is None:
                            print(f"  The motor did not answer on ID {tgt} after the change. Stopping.")
                            return 1
                        known.add(tgt)
                        print(f"  OK {name}: ID {old} -> {tgt}")
                        break
                    msg = f"ID {old} reads badly: two new motors on the same number. Unplug the last one."
                if msg and msg != warned:
                    print("  " + msg)
                    warned = msg
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        now = ping()
        if parked and 1 not in now and PARK_ID in now:
            bus.change_id(PARK_ID, 1)                       # motor 1 back from its waiting number
            now = ping()
        print(f"\nDone. Motors on the board now: {sorted(now)}")
        print("Clean reads (10 = good): " + ", ".join(f"ID {i}: {clean(i)}/10" for i in sorted(now)))
        bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
