"""A servo board that hangs: find it and re-plug its USB in software, once.

A board behind the USB hub sometimes hangs (14 Dec 2026: the right arm board; the wheel board earlier):
opening its port never returns, so the servo probe times out and copy mode refuses because both arms must
answer. The server then asks each named board in turn whether its port opens (a short child process, so a
hung open can be killed) and re-plugs the one that does not, through the root helper
deploy/kiro-board-replug (sudo -n, no password window; deploy/README.md step 6c). It never moves anything.

Codes for the page (BOARD_<code>:<role>, web/shared.js):
  RESTARTED  the board was re-plugged and its port opens again
  MOVE_PORT  it still hangs after the re-plug, or it hung again soon after: move its USB cable to a port on
             the Jetson itself, not the hub
  NO_HELPER  the helper or its sudo rule is not installed: it cannot be re-plugged by itself
"""
from __future__ import annotations

import os
import subprocess
import sys
import time

HELPER = "/usr/local/sbin/kiro-board-replug"
SUDO = "/usr/bin/sudo"
OPEN_TIMEOUT_S = 3.0      # a good board opens in milliseconds
HELPER_TIMEOUT_S = 20.0
BACK_TIMEOUT_S = 10.0     # the kernel took 6 s to see the right arm board again (14 Dec 2026)
AGAIN_S = 300.0           # a board that hangs again within this time is not re-plugged again: move it
ROLES = ("right_follower", "left_follower", "right_leader", "left_leader", "base")
# Opens the port the way pyserial does (no wait for a carrier) and closes it at once. Reads and writes nothing.
OPEN_TEST = "import os, sys; os.close(os.open(sys.argv[1], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK))"


def _open(dev: str, timeout: float) -> int | None:
    """Exit code of the open test (0 = opened), None when open() did not return in time."""
    try:
        return subprocess.run([sys.executable, "-c", OPEN_TEST, dev], capture_output=True, timeout=timeout).returncode
    except subprocess.TimeoutExpired:
        return None


def hangs(dev: str, timeout: float = OPEN_TIMEOUT_S) -> bool:
    """True when opening the port does not return in time (a hung board; the child is killed). A port that is
    missing or refused (permissions) is not hung: re-plugging would not help."""
    return os.path.exists(dev) and _open(dev, timeout) is None


def due(last: float | None, now: float, again: float = AGAIN_S) -> bool:
    """May this board be re-plugged now? Not when it was re-plugged a short while ago: hanging again means
    the re-plug does not help on that port."""
    return last is None or now - last >= again


def replug(role: str) -> tuple[str, str]:
    """Run the root helper for one board. Returns (code, detail): code REPLUGGED, NOT_ON_USB, NO_HELPER or FAILED."""
    if role not in ROLES:
        return "FAILED", "unknown board"
    if not os.access(HELPER, os.X_OK):
        return "NO_HELPER", f"{HELPER} is not installed"
    try:
        r = subprocess.run([SUDO, "-n", HELPER, role], capture_output=True, text=True, timeout=HELPER_TIMEOUT_S)
    except FileNotFoundError:
        return "NO_HELPER", f"{SUDO} not found"
    except (OSError, subprocess.TimeoutExpired) as e:
        return "FAILED", f"{type(e).__name__}: {e}"
    said = (r.stdout.strip().splitlines() or [""])[-1][:200]
    if r.stderr.lstrip().startswith("sudo:"):        # sudo itself said no: the rule is not installed
        return "NO_HELPER", r.stderr.strip().splitlines()[0][:200]
    return {0: "REPLUGGED", 2: "NOT_ON_USB"}.get(r.returncode, "FAILED"), said


def back(dev: str, timeout: float = BACK_TIMEOUT_S) -> bool:
    """After a re-plug: wait until the board's /dev name is back and its port opens."""
    end = time.monotonic() + timeout
    time.sleep(1.0)                                 # the old name may still be there for a moment
    while time.monotonic() < end:
        if os.path.exists(dev) and _open(dev, OPEN_TIMEOUT_S) == 0:
            return True
        time.sleep(0.5)
    return False


def fix(role: str, dev: str, last: float | None, now: float, free=lambda: True) -> tuple[str | None, str, bool]:
    """The whole step for one board: (code, detail, re-plugged). code None = nothing to do: the port does not
    hang, or a program took the port meanwhile (free() is asked right before the re-plug)."""
    if not hangs(dev):
        return None, "", False
    if not due(last, now):
        return "MOVE_PORT", "hung again soon after a re-plug", False
    if not free():
        return None, "", False
    code, detail = replug(role)
    if code == "NO_HELPER":
        return code, detail, False
    if code == "REPLUGGED" and back(dev):
        return "RESTARTED", detail, True
    return "MOVE_PORT", f"{code}: {detail}", code == "REPLUGGED"
