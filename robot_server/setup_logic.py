"""Robot setup page: the pure decisions, no hardware. Tested in tests/test_setup_logic.py.

Every robot is made to fit one standard instead of the code fitting each robot:
arm motors 1-6 (shoulder pan .. gripper), wheel motors front-left 9, front-right 10,
rear-left 7, rear-right 8 (the old wheel program's `ids` [9, 10, 7, 8]).
"""
from __future__ import annotations

ARM_IDS = (1, 2, 3, 4, 5, 6)
ARM_JOINTS = {1: "shoulder_pan", 2: "shoulder_lift", 3: "elbow_flex", 4: "wrist_flex", 5: "wrist_roll", 6: "gripper"}
WHEELS = {"fl": 9, "fr": 10, "rl": 7, "rr": 8}       # position -> standard motor ID
WHEEL_IDS = tuple(sorted(WHEELS.values()))
ARM_ROLES = ("right_follower", "left_follower", "right_leader", "left_leader")
CAM_ROLES = ("cam_right_wrist", "cam_left_wrist")
SCAN_IDS = range(0, 21)          # new motors are ID 1, temporary IDs while renumbering are 20+
TEMP_ID = 20
MOVED_DEG = 15.0                 # a hand move counts from this much travel
STEPS_PER_TURN = 4096


def board_kind(ids: list[int], shared: list[int]) -> str:
    """What a servo board drives, from the motor IDs that answer.
    'new' = several factory-new motors all on ID 1 (cannot tell arm from wheels yet)."""
    s = set(ids)
    if not s:
        return "empty"
    if s == {1} and 1 in shared:
        return "new"
    if s <= set(WHEEL_IDS):
        return "wheels"
    if s <= set(ARM_IDS):
        return "arm"
    return "mixed"


def board_issues(kind: str, ids: list[int], shared: list[int]) -> list[dict]:
    """Problems to fix before the board can be used. Codes: shared (one ID answered by several motors),
    missing (expected motors that do not answer), empty (no motor answers: power or cable), mixed."""
    out: list[dict] = []
    if shared:
        out.append({"code": "shared", "ids": sorted(shared)})
    if kind == "empty":
        out.append({"code": "empty", "ids": []})
    elif kind == "mixed":
        out.append({"code": "mixed", "ids": sorted(ids)})
    elif kind in ("arm", "wheels"):
        want = ARM_IDS if kind == "arm" else WHEEL_IDS
        missing = [i for i in want if i not in ids]
        if missing:
            out.append({"code": "missing", "ids": missing})
    return out


def wheel_plan(found: dict[str, int]) -> list[tuple[int, int]]:
    """ID changes (old, new) that bring the wheels found by hand to the standard layout.
    found: position -> the ID that moved when that wheel was turned. Every old ID first goes to a
    temporary ID, then to its new one, so swaps and cycles never meet an ID that is still taken."""
    if set(found) != set(WHEELS):
        raise ValueError("turn all four wheels first")
    if len(set(found.values())) != 4:
        raise ValueError("two wheels answered with the same ID")
    moves = [(found[p], WHEELS[p]) for p in sorted(WHEELS) if found[p] != WHEELS[p]]
    if not moves:
        return []
    if any(old >= TEMP_ID for old, _ in moves):
        raise ValueError("a wheel has a temporary ID: scan again")
    temps = {old: TEMP_ID + i for i, (old, _) in enumerate(moves)}
    return [(old, temps[old]) for old, _ in moves] + [(temps[old], new) for old, new in moves]


def travel(positions: list[int]) -> int:
    """Total steps a motor turned through a list of readings (0..4095, wrapping)."""
    total = 0
    for a, b in zip(positions, positions[1:]):
        total += abs((b - a + STEPS_PER_TURN // 2) % STEPS_PER_TURN - STEPS_PER_TURN // 2)
    return total


def picked(travels: dict, min_deg: float = MOVED_DEG):
    """The one motor that was clearly moved by hand: at least min_deg, and twice the next one
    (moving a joint jiggles its neighbours a little). None when nothing or no single motor moved."""
    if not travels:
        return None
    ranked = sorted(travels.items(), key=lambda kv: kv[1], reverse=True)
    best, steps = ranked[0]
    if steps * 360 / STEPS_PER_TURN < min_deg:
        return None
    if len(ranked) > 1 and ranked[1][1] * 2 > steps:
        return None
    return best


def arm_progress(roles: dict) -> dict:
    """roles: role -> {'state': ok|pending|off|none|warn, ...} from the registration program.
    Followers are needed; leaders are optional (a robot may be driven from the laptop)."""
    need = [r for r in ARM_ROLES if r.endswith("follower")]
    done = [r for r in need if (roles.get(r) or {}).get("state") == "ok"]
    return {"need": len(need), "done": len(done), "ok": len(done) == len(need)}
