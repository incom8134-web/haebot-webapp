"""Robot setup page: board kinds, problems, the wheel renumbering plan and the hand-move pick."""
import pytest

from robot_server import setup_logic as sl


def test_board_kind():
    assert sl.board_kind([], []) == "empty"
    assert sl.board_kind([1], [1]) == "new"            # four new wheel motors all on ID 1
    assert sl.board_kind([1], []) == "arm"             # one motor on ID 1: an arm with 2-6 missing
    assert sl.board_kind([1, 2, 3, 4, 5], []) == "arm"
    assert sl.board_kind([7, 8, 9, 10], []) == "wheels"
    assert sl.board_kind([1, 7], []) == "mixed"


def test_board_issues():
    assert sl.board_issues("arm", [1, 2, 3, 4, 5, 6], []) == []
    assert sl.board_issues("arm", [1, 2, 3, 4], []) == [{"code": "missing", "ids": [5, 6]}]
    assert sl.board_issues("wheels", [7, 9], []) == [{"code": "missing", "ids": [8, 10]}]
    assert sl.board_issues("new", [1], [1]) == [{"code": "shared", "ids": [1]}]
    assert sl.board_issues("empty", [], []) == [{"code": "empty", "ids": []}]


def test_an_echoing_board_is_told_apart_from_a_motor():
    sent = sl.ping_packet(sl.ECHO_ID)
    assert sl.ping_packet(1) == bytes([0xFF, 0xFF, 1, 2, 1, 0xFB])      # what scservo_sdk sends to ping ID 1
    assert sl.is_echo(sent, sent)                                       # 14 Dec 2026: the new leader board
    assert sl.is_echo(sent, b"\x00" + sent + b"\xff\xff")              # line noise around it
    assert not sl.is_echo(sent, b"")                                    # a good board: nobody has ID 253
    assert not sl.is_echo(sent, bytes([0xFF, 0xFF, 253, 2, 0, ~(253 + 2) & 0xFF]))   # a motor on 253 replies
    assert not sl.is_echo(sent, sent[:4])                               # half a packet


def test_an_echoing_board_lists_no_motors():
    assert sl.board_kind(list(range(13)) + [sl.PARK_ID], [], echo=True) == "echo"
    assert sl.board_issues("echo", [], []) == [{"code": "echo", "ids": []}]


def test_cfg_targets_hand_out_id_1_last():
    assert sl.cfg_targets("arm") == [6, 5, 4, 3, 2, 1]          # new motors arrive as ID 1: it is given out last
    assert sl.cfg_targets("wheels") == [9, 10, 7, 8]           # front left, front right, rear left, rear right
    assert dict(zip(sl.WHEEL_ORDER, sl.cfg_targets("wheels"))) == sl.WHEELS


def test_motor_1_is_parked_only_when_new_motors_are_coming():
    t = sl.cfg_targets("arm")
    assert sl.park_needed("arm", {1, 2, 3, 4, 5}, t)            # the gripper is still to come, as ID 1
    assert not sl.park_needed("arm", {1, 2, 3, 4, 5, 6}, t)     # complete
    assert not sl.park_needed("arm", set(), t)                  # all new: ID 1 is handed out last anyway
    assert not sl.park_needed("wheels", {1}, sl.cfg_targets("wheels"))
    assert sl.board_kind([2, 3, sl.PARK_ID], []) == "arm"       # a parked motor 1 still counts as an arm motor


def test_travel_wraps_around():
    assert sl.travel([4090, 5, 20]) == 11 + 15
    assert sl.travel([100, 50, 100]) == 100
    assert sl.travel([7]) == 0


def test_picked_needs_one_clear_mover():
    assert sl.picked({}) is None
    assert sl.picked({("a", 1): 100}) is None                       # under 15 degrees
    assert sl.picked({("a", 2): 600, ("a", 1): 80}) == ("a", 2)      # a neighbour jiggled
    assert sl.picked({("a", 2): 600, ("b", 2): 500}) is None         # two arms moved at once


def test_arm_progress_needs_both_followers():
    roles = {"right_follower": {"state": "ok"}, "left_follower": {"state": "off"}}
    assert sl.arm_progress(roles) == {"need": 2, "done": 1, "ok": False}
    roles["left_follower"]["state"] = "ok"
    assert sl.arm_progress(roles)["ok"]
