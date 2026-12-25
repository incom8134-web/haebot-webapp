"""calibration_and_motor_setup/find_board.py: find a servo board by unplugging it (24 Dec 2026)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "calibration_and_motor_setup"))
import find_board as fb  # noqa: E402

A, B = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B90149882-if00", "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93149344-if00"


def run(states, timeout=120.0):
    """Board lists seen one after the other (the last one repeats); fake clock, no sleeping."""
    seen, t, said = list(states), [0.0], []

    def boards():
        return set(seen.pop(0) if len(seen) > 1 else seen[0])

    def sleep(s):
        t[0] += s
    return fb.find_by_unplug("left arm's", timeout, boards, sleep, lambda: t[0], said.append), said


def test_the_board_that_was_unplugged_is_found_after_it_comes_back():
    board, said = run([{A, B}, {A, B}, {A}, {A}, {A, B}])
    assert board == B and "9344" in said[1]


def test_nothing_unplugged_gives_none():
    board, said = run([{A, B}], timeout=3)
    assert board is None and "No board was unplugged." in said


def test_a_board_that_does_not_come_back_gives_none():
    board, said = run([{A, B}, {A}])
    assert board is None and "did not come back" in said[-1]


def test_two_boards_unplugged_at_once_waits_for_one():
    board, _ = run([{A, B}, set(), {A, B}, {B}, {A, B}])
    assert board == A
    assert fb.gone_board({A, B}, {A, B}) is None and fb.gone_board({A, B}, set()) == "many"


def test_another_program_on_the_board_is_found(tmp_path):
    """25 Dec 2026: the same leader was calibrated in two terminal tabs at once."""
    board = tmp_path / "ttyACM0"
    board.write_text("")
    for pid, cmd in ((4242, ["/home/x/lerobot-venv/bin/python", "/k/calibrate_arm.py", "left_leader", "new"]),
                     (4343, ["/usr/bin/bash"])):
        (tmp_path / "proc" / str(pid) / "fd").mkdir(parents=True)
        (tmp_path / "proc" / str(pid) / "cmdline").write_bytes("\0".join(cmd).encode() + b"\0")
    (tmp_path / "proc" / "4242" / "fd" / "3").symlink_to(board)
    (tmp_path / "proc" / "4343" / "fd" / "0").symlink_to(tmp_path / "other")
    assert fb.port_users(str(board), str(tmp_path / "proc")) == [(4242, "calibrate_arm.py left_leader new")]
