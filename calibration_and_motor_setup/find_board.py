"""Find a servo board by unplugging it, like LeRobot's lerobot-find-port (24 Dec 2026): the user does not need
to know serial numbers. Unplug the board's USB cable, the board that went away is the one, plug it back in.
Then the board can get the robot's name for it (/dev/so101_<role>), so the robot finds it later.
Standard library only: used by calibrate_arm.py and set_motor_ids.py."""
import glob
import os
import subprocess
import time

KIRO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SO101 = os.path.expanduser(os.environ.get("KIRO_SO101_DIR", "~/so101"))


def boards() -> set:
    """The servo boards on USB (CH343 chip, 1a86), by their stable /dev/serial/by-id name."""
    return {p for p in glob.glob("/dev/serial/by-id/*") if "1a86" in p}


def names() -> dict:
    """Board (real tty) -> its robot name (so101_right_follower, ...), if it has one."""
    return {os.path.realpath(p): os.path.basename(p) for p in glob.glob("/dev/so101_*")}


def port_users(dev: str, proc: str = "/proc") -> list:
    """[(pid, what)] of the other programs that have this board open. 25 Dec 2026: the same leader was
    calibrated in two terminal tabs at once; both read the board, the readings stayed at 0 degrees and a file
    with no movement was saved."""
    real, me, out = os.path.realpath(dev), os.getpid(), {}
    for fd in glob.glob(f"{proc}/[0-9]*/fd/*"):
        try:
            pid = int(fd.split("/")[-3])
            if pid != me and pid not in out and os.readlink(fd) == real:
                with open(f"{proc}/{pid}/cmdline", "rb") as f:
                    args = [os.path.basename(a) for a in f.read().decode(errors="replace").split("\0") if a]
                out[pid] = " ".join(args[1:4] if len(args) > 1 and args[0].startswith("python") else args[:3])
        except (OSError, ValueError):
            pass
    return sorted(out.items())


def serial_of(board: str) -> str:
    return board.split("Serial_")[-1].split("-")[0]


def gone_board(before: set, now: set):
    """The one board that went away, None while none did. 'many' when several went away at once."""
    gone = before - now
    if len(gone) > 1:
        return "many"
    return next(iter(gone)) if gone else None


def find_by_unplug(what: str, timeout: float = 120.0, list_boards=boards, sleep=time.sleep, clock=time.monotonic,
                   say=print):
    """Ask to unplug the board of `what` and plug it back in. Returns its by-id path, or None (nothing unplugged
    in time, or it did not come back)."""
    before = list_boards()
    if not before:
        say("No servo board found. Check its USB cable.")
        return None
    say(f"\n>>> UNPLUG the USB cable of the {what} board now, then plug it back in.\n"
        "    (Leave the other boards plugged in. Ctrl+C = choose from a list instead.)")
    end, found = clock() + timeout, None
    while clock() < end:
        now = list_boards()
        g = gone_board(before, now)
        if g == "many":
            say("More than one board went away. Plug them all back in, then unplug only one.")
            while list_boards() != before and clock() < end:
                sleep(0.2)
            continue
        if g:
            found = g
            break
        before |= now                       # a board plugged in meanwhile counts as well
        sleep(0.2)
    if not found:
        say("No board was unplugged.")
        return None
    say(f"Found it: board with serial ending {serial_of(found)[-4:]}. Now plug it back in.")
    end = clock() + 60
    while found not in list_boards():
        if clock() > end:
            say("It did not come back. Check the cable (a port on the Jetson works better than the hub).")
            return None
        sleep(0.2)
    sleep(1.5)                              # udev makes its /dev/so101_* name again
    say("It is back.")
    return found


def name_board(role: str, board: str, say=print) -> bool:
    """Give the board the robot's name for its role (right_follower, left_follower, ...), no password:
    the old registration program stages it, setup_tool.py apply writes it (keeps old names that are stuck)."""
    py = os.path.join(KIRO, ".venv", "bin", "python")
    steps = [[os.path.join(SO101, "run_device_setup.sh"), "--assign", role, os.path.realpath(board), "--yes"],
             [py if os.path.exists(py) else "python3", os.path.join(KIRO, "robot_server", "setup_tool.py"), "apply"]]
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    for cmd in steps:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=90, env=env)
        if p.returncode != 0:
            say("Naming failed: " + ((p.stdout + p.stderr).strip().splitlines() or ["no output"])[-1][:200])
            return False
    for _ in range(20):                     # udev makes the link
        if os.path.realpath(f"/dev/so101_{role}") == os.path.realpath(board):
            say(f"Named: /dev/so101_{role}")
            return True
        time.sleep(0.25)
    say(f"Named, but /dev/so101_{role} did not appear yet. Unplug and plug the board once more.")
    return False
