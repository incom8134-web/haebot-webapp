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


# ------------------------------------------------- plug in and click (14 Dec 2026)
# What a new device may be named, in the order the page offers it: grey leader, yellow leader, right arm, left arm.
BOARD_CHOICES = {"arm": ("right_leader", "left_leader", "right_follower", "left_follower"), "wheels": ("base",)}
CAM_CHOICES = ("cam_right_wrist", "cam_left_wrist")


def found(scan: dict) -> list[dict]:
    """Devices that are plugged in and still need a name, for the page's "New board found" / "New camera found".
    A device is new when no name points at it, or its name does not work yet (not applied, needs naming again).
    Each item: what = board (choose one of `roles`) | camera (choose a hand) | faulty (the board sends back every
    byte, PR #30: never a new arm, named or not) | check (no arm or wheel motor answers: `code` is the board kind).
    `taken` = roles another plugged-in device already has (shown, not clickable); `named` = its own role, if any.
    A board another program holds open cannot be read and is left out."""
    roles = scan.get("roles") or {}
    ok = {k for k, v in roles.items() if (v or {}).get("state") == "ok"}
    out: list[dict] = []
    for b in scan.get("boards") or []:
        kind, role = b.get("kind"), b.get("role")
        item = {"dev": b["dev"], "port": b.get("port", ""), "ids": b.get("ids", []), "named": role}
        if kind == "echo":
            out.append({**item, "what": "faulty", "roles": [], "taken": []})
        elif kind == "busy" or (role and role in ok):
            continue
        elif kind in BOARD_CHOICES:
            choose = BOARD_CHOICES[kind]
            out.append({**item, "what": "board", "roles": list(choose), "taken": [r for r in choose if r in ok and r != role]})
        else:
            out.append({**item, "what": "check", "code": "error" if b.get("error") else kind, "roles": [], "taken": []})
    for c in scan.get("cameras") or []:
        role = c.get("role")
        if c.get("top") or (role and role in ok):
            continue
        out.append({"dev": c["dev"], "port": c.get("port", ""), "ids": [], "named": role, "what": "camera",
                    "roles": list(CAM_CHOICES), "taken": [r for r in CAM_CHOICES if r in ok and r != role]})
    return out


def apply_blockers(work: dict, system: dict) -> list[str]:
    """Names that stop the registration program's --apply. work: role -> (problem, rule line) of the names to
    apply; system: role -> the rule line that is in /etc/udev now. The old program refuses when ANY name has a
    problem; here a name blocks only if applying would change its rule. An old name whose device is gone and
    whose rule is already in the system unchanged (the old robot's wrist cameras, registered by USB port) is
    kept exactly as it is and never blocks a new name."""
    return sorted(k for k, (problem, line) in work.items() if problem and system.get(k) != line)


class PlugWatch:
    """Notices a USB device plugged in or out, from a cheap list of device nodes (the server reads it every
    second while the engineer tools are open). A scan is due once the list has stayed the same for `settle` s.
    A new board that could not be read (the modem service holds a new USB serial port for a few seconds) asks
    for another scan `retry` s later, at most `retries` times for one list."""

    def __init__(self, settle: float = 2.0, retry: float = 5.0, retries: int = 3):
        self.settle, self.retry, self.retries = settle, retry, retries
        self.seen = self.done = None
        self.since, self.retry_at, self.left = 0.0, None, retries

    def due(self, sig, now: float) -> bool:
        if sig != self.seen:
            self.seen, self.since = sig, now
            return False
        if now - self.since < self.settle:
            return False
        return sig != self.done or (self.retry_at is not None and now >= self.retry_at)

    def scanned(self, sig, now: float, unread: bool) -> None:
        """A scan ran (or failed) with the device list `sig`. unread: a new board could not be read."""
        if sig != self.done:
            self.done, self.left = sig, self.retries
        self.retry_at = None
        if unread and self.left > 0:
            self.left -= 1
            self.retry_at = now + self.retry


def unread_new(scan: dict) -> bool:
    """A board without a working name that another program holds open (the modem service right after it is
    plugged in): scan again a little later (PlugWatch)."""
    roles = scan.get("roles") or {}
    return any(b.get("kind") == "busy" and (roles.get(b.get("role")) or {}).get("state") != "ok"
               for b in scan.get("boards") or [])
