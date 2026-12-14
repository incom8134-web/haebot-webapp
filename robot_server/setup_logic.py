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
WHEEL_ORDER = ("fl", "fr", "rl", "rr")
ARM_ROLES = ("right_follower", "left_follower", "right_leader", "left_leader")
CAM_ROLES = ("cam_right_wrist", "cam_left_wrist")
PARK_ID = 21                     # motor 1 waits here while new motors (all ID 1 from the factory) are plugged in
SCAN_IDS = list(range(0, 13)) + [PARK_ID]   # factory 1, arms 1-6, wheels 7-10, and a parked motor 1
MOVED_DEG = 15.0                 # a hand move counts from this much travel
STEPS_PER_TURN = 4096
ECHO_ID = 253                    # no motor has this ID: only an echoing board "answers" a ping to it


def ping_packet(sid: int) -> bytes:
    """The Feetech ping instruction for one ID: header, ID, length 2, PING (1), checksum."""
    return bytes([0xFF, 0xFF, sid, 2, 1, ~(sid + 2 + 1) & 0xFF])


def is_echo(sent: bytes, got: bytes) -> bool:
    """The board sent our own packet back. A motor's reply differs (its status byte sits where the
    instruction was), so an echoing board makes every ID look present with garbage values."""
    return bool(sent) and bytes(sent) in bytes(got)


def board_kind(ids: list[int], shared: list[int], echo: bool = False) -> str:
    """What a servo board drives, from the motor IDs that answer.
    'new' = several factory-new motors all on ID 1 (cannot tell arm from wheels yet).
    'echo' = the board sends back every byte, so no motor can be read (jumper caps or power)."""
    if echo:
        return "echo"
    s = {1 if i == PARK_ID else i for i in ids}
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
    missing (expected motors that do not answer), empty (no motor answers: power or cable), mixed,
    echo (the board sends back what it receives)."""
    out: list[dict] = []
    if kind == "echo":
        return [{"code": "echo", "ids": []}]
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


def cfg_targets(kind: str) -> list[int]:
    """The motor IDs a part gets, in the order its cables are plugged in. An arm goes 6 (gripper) down to 1:
    every new motor arrives as ID 1, so ID 1 is handed out last and never meets another ID 1."""
    return [6, 5, 4, 3, 2, 1] if kind == "arm" else [WHEELS[p] for p in WHEEL_ORDER]


def park_needed(kind: str, present: set[int], targets: list[int]) -> bool:
    """An arm with a motor already on ID 1 that still misses motors: park motor 1 (PARK_ID) so the
    new ones, which arrive as ID 1, do not share its ID."""
    return kind == "arm" and 1 in present and any(t not in present for t in targets)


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
