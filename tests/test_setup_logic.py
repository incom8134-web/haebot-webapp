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


def apply(plan, ids):
    """Run a plan on a set of IDs the way the servo bus would: an ID may only move to a free ID."""
    ids = set(ids)
    for old, new in plan:
        assert old in ids and new not in ids, (old, new, ids)
        ids.remove(old)
        ids.add(new)
    return ids


def test_wheel_plan_reaches_the_standard_layout():
    # 9 Dec 2026: the new robot's wheels were set FR 7, FL 8, RR 9, RL 10 from the old notes
    found = {"fr": 7, "fl": 8, "rr": 9, "rl": 10}
    plan = sl.wheel_plan(found)
    assert apply(plan, found.values()) == {7, 8, 9, 10}
    where = dict(found)
    for old, new in plan:
        for p, i in where.items():
            if i == old:
                where[p] = new
    assert where == sl.WHEELS
    assert all(new != old for old, new in plan)


def test_wheel_plan_nothing_to_do_and_refusals():
    assert sl.wheel_plan(dict(sl.WHEELS)) == []
    with pytest.raises(ValueError):
        sl.wheel_plan({"fl": 9, "fr": 10, "rl": 7})          # one wheel not turned yet
    with pytest.raises(ValueError):
        sl.wheel_plan({"fl": 9, "fr": 9, "rl": 7, "rr": 8})  # the same ID twice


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
