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


# ------------------------------------------------- plug in and click (14 Dec 2026)
def _scan(boards=(), cameras=(), **states):
    roles = {k: {"state": v} for k, v in states.items()}
    return {"boards": list(boards), "cameras": list(cameras), "roles": roles}


def _board(dev, kind, role=None, ids=(1, 2, 3, 4, 5, 6), **kw):
    return {"dev": dev, "port": "2.1", "kind": kind, "role": role, "ids": list(ids), **kw}


def test_a_new_arm_board_offers_the_four_arm_names_and_a_named_one_is_left_alone():
    sc = _scan([_board("new", "arm"), _board("grey-arm", "arm", role="right_follower")], right_follower="ok")
    (f,) = sl.found(sc)
    assert f["what"] == "board" and f["dev"] == "new" and f["named"] is None
    assert f["roles"] == ["right_leader", "left_leader", "right_follower", "left_follower"]   # grey, yellow, right, left
    assert f["taken"] == ["right_follower"]                    # the right arm is plugged in: not clickable


def test_a_name_that_does_not_work_yet_is_offered_again():
    # 14 Dec 2026: the grey leader was assigned (pending) but --apply refused, so it had no /dev name
    (f,) = sl.found(_scan([_board("grey-leader", "arm", role="right_leader")], right_leader="pending"))
    assert f["what"] == "board" and f["named"] == "right_leader" and f["taken"] == []


def test_an_echoing_board_is_faulty_never_a_new_arm():
    sc = _scan([_board("bad", "echo", ids=()), _board("bad-named", "echo", role="right_leader", ids=())], right_leader="ok")
    assert [(f["what"], f["roles"]) for f in sl.found(sc)] == [("faulty", []), ("faulty", [])]


def test_boards_that_cannot_be_named_yet():
    sc = _scan([_board("w", "wheels", ids=(7, 8, 9, 10)), _board("e", "empty", ids=()), _board("x", "empty", ids=(), error="cannot open"),
                _board("n", "new", ids=(1,)), _board("held", "busy", ids=())])
    got = [(f["dev"], f["what"], f.get("code"), f["roles"]) for f in sl.found(sc)]
    assert got == [("w", "board", None, ["base"]), ("e", "check", "empty", []), ("x", "check", "error", []), ("n", "check", "new", [])]
    assert sl.unread_new(sc)                                    # "held": another program has it open, look again
    assert not sl.unread_new(_scan([_board("arm", "busy", role="left_follower")], left_follower="ok"))   # teleop running


def test_a_new_wrist_camera_offers_both_hands():
    cams = [{"dev": "/dev/video0", "port": "1.1", "top": True, "role": None},
            {"dev": "/dev/video8", "port": "2.3.3", "top": False, "role": None},
            {"dev": "/dev/video10", "port": "2.3.2", "top": False, "role": "cam_left_wrist"}]
    (f,) = sl.found(_scan(cameras=cams, cam_left_wrist="ok", cam_right_wrist="warn"))
    assert f["what"] == "camera" and f["dev"] == "/dev/video8"
    assert f["roles"] == ["cam_right_wrist", "cam_left_wrist"] and f["taken"] == ["cam_left_wrist"]


def test_old_broken_names_never_block_a_new_name():
    # the old robot's wrist cameras, by USB port, nothing plugged in there: kept exactly as they are
    system = {"cam_left_wrist": "PATH 2.4.2", "cam_right_wrist": "PATH 2.3", "right_leader": "SERIAL OLD"}
    work = {"cam_left_wrist": ("port empty", "PATH 2.4.2"), "cam_right_wrist": ("port empty", "PATH 2.3"),
            "right_leader": ("", "SERIAL 5D00000001")}
    assert sl.apply_blockers(work, system) == []
    # a name that would change and has a problem still blocks
    assert sl.apply_blockers({**work, "cam_right_wrist": ("no port", "PATH ?")}, system) == ["cam_right_wrist"]
    assert sl.apply_blockers({"left_leader": ("no port", "X")}, {}) == ["left_leader"]
    assert sl.apply_blockers({}, system) == []


def test_plug_watch_scans_once_the_usb_list_is_still():
    w = sl.PlugWatch(settle=2, retry=5, retries=2)
    assert not w.due(("a",), 0)              # first look
    assert not w.due(("a",), 1)              # not still for long enough
    assert w.due(("a",), 2)
    w.scanned(("a",), 2, unread=False)
    assert not w.due(("a",), 30)             # nothing changed: no scan
    assert not w.due(("a", "b"), 31)         # plugged in: wait until it settles
    assert w.due(("a", "b"), 33)
    w.scanned(("a", "b"), 33, unread=True)   # the new board was held by the modem service
    assert not w.due(("a", "b"), 34) and w.due(("a", "b"), 38)
    w.scanned(("a", "b"), 38, unread=True)
    assert w.due(("a", "b"), 43)
    w.scanned(("a", "b"), 43, unread=True)   # two retries used up
    assert not w.due(("a", "b"), 100)
