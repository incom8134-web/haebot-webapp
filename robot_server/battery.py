"""Battery percent from the supply voltage the servos report.

The servos run straight from the battery, and every servo reports the voltage it gets.
The health loop reads them (servo_probe.py, read only) and passes the median here.
The percent is the rested-voltage table for the pack, so it is an estimate: driving pulls
the voltage down for a moment. There is no current, health or cycle count.

The robot's pack since 11 Dec 2026: a Volton 12 V 45 Ah lithium-ion pack with LG cells,
3 in series (12.6 V full). KIRO_BATT_CHEMISTRY, KIRO_BATT_CELLS and KIRO_BATT_CAPACITY_AH
override it.
"""
from __future__ import annotations

import logging
import math
import os
import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone

log = logging.getLogger("kiro.battery")

# Rested open-circuit voltage per cell, percent. A rough lookup, not a gauge.
OCV_TABLES = {
    "lipo": (
        (3.40, 0), (3.55, 10), (3.65, 20), (3.72, 30), (3.77, 40), (3.81, 50),
        (3.84, 60), (3.87, 70), (3.90, 76), (3.93, 80), (4.00, 90), (4.10, 95), (4.20, 100),
    ),
    "li-ion": (
        (3.00, 0), (3.40, 5), (3.55, 10), (3.65, 20), (3.72, 30), (3.76, 40),
        (3.80, 50), (3.84, 60), (3.88, 70), (3.94, 80), (4.02, 90), (4.12, 95), (4.20, 100),
    ),
    "lifepo4": (
        (2.50, 0), (2.90, 5), (3.05, 10), (3.15, 20), (3.20, 30), (3.25, 40),
        (3.27, 50), (3.29, 60), (3.30, 70), (3.32, 80), (3.35, 90), (3.40, 95), (3.60, 100),
    ),
}

API_FIELDS = (
    "source", "updated_at", "voltage_v", "cell_voltage_v", "percent", "cells", "chemistry",
    "capacity_ah", "age_s",
)

# A servo reading older than this is not shown (the boards are skipped while a program uses them).
MOTOR_STALE_S = 1800.0

_CHEM_ALIASES = {
    "li-po": "lipo", "lipolymer": "lipo",
    "liion": "li-ion", "lion": "li-ion", "nmc": "li-ion",
    "life": "lifepo4", "lfp": "lifepo4",
}


def normalize_chemistry(name: str) -> str:
    key = (name or "").strip().lower().replace("_", "").replace(" ", "").replace("–", "-")
    if key in OCV_TABLES:
        return key
    return _CHEM_ALIASES.get(key, "li-ion")


def ocv_percent(chemistry: str, cell_v: float) -> float:
    """Percent from a rested cell voltage. Flat outside the table."""
    table = OCV_TABLES[normalize_chemistry(chemistry)]
    if cell_v <= table[0][0]:
        return float(table[0][1])
    if cell_v >= table[-1][0]:
        return float(table[-1][1])
    for (v0, p0), (v1, p1) in zip(table, table[1:]):
        if v0 <= cell_v <= v1 and v1 != v0:
            return p0 + (cell_v - v0) / (v1 - v0) * (p1 - p0)
    return float(table[-1][1])


def ocv_volts(chemistry: str, percent: float) -> float:
    """Rested cell voltage for a percent. The inverse of ocv_percent on the same table."""
    table = OCV_TABLES[normalize_chemistry(chemistry)]
    p = max(0.0, min(100.0, float(percent)))
    if p <= table[0][1]:
        return float(table[0][0])
    if p >= table[-1][1]:
        return float(table[-1][0])
    for (v0, p0), (v1, p1) in zip(table, table[1:]):
        if p0 <= p <= p1 and p1 != p0:
            return v0 + (p - p0) / (p1 - p0) * (v1 - v0)
    return float(table[-1][0])


def _opt_float(value) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _round(value: float | None, places: int) -> float | None:
    return None if value is None or not math.isfinite(value) else round(float(value), places)


def _env_number(name: str, default: float, lo: float, hi: float) -> float:
    raw = os.environ.get(name, "").strip()
    if not raw:
        return default
    try:
        value = float(raw)
    except ValueError:
        log.warning("battery: %s=%r is not a number, using %s", name, raw, default)
        return default
    if not lo <= value <= hi:
        log.warning("battery: %s=%s is outside %s..%s, using %s", name, value, lo, hi, default)
        return default
    return value


def motor_volts(boards: dict) -> float | None:
    """Battery voltage from a servo_probe result: the median of every servo's supply voltage.

    Servos that report about 0 V (no power) are left out. None when no servo was read.
    """
    volts = sorted(
        float(servo["v"])
        for board in (boards or {}).values() if isinstance(board, dict)
        for servo in (board.get("servos") or {}).values()
        if isinstance(servo, dict) and _opt_float(servo.get("v")) is not None and servo["v"] > 1.0
    )
    if not volts:
        return None
    mid = len(volts) // 2
    return volts[mid] if len(volts) % 2 else (volts[mid - 1] + volts[mid]) / 2


@dataclass(frozen=True)
class BatteryConfig:
    """The pack. Defaults are the robot's Volton 12 V 45 Ah lithium-ion pack (3 cells)."""

    chemistry: str = "li-ion"
    cells: int = 3
    capacity_ah: float = 45.0

    @classmethod
    def from_env(cls) -> "BatteryConfig":
        return cls(
            chemistry=normalize_chemistry(os.environ.get("KIRO_BATT_CHEMISTRY", "li-ion")),
            cells=int(_env_number("KIRO_BATT_CELLS", 3, 1, 24)),
            capacity_ah=_env_number("KIRO_BATT_CAPACITY_AH", 45.0, 0.1, 1000.0),
        )


def mock_volts(t: float, cfg: BatteryConfig) -> float:
    """A pretend pack around 76%, wandering a little. t is seconds since the monitor started."""
    return (ocv_volts(cfg.chemistry, 76.0) + 0.015 * math.sin(t / 3.0)) * cfg.cells


class BatteryMonitor:
    """The latest servo voltage, or a pretend pack in mock mode. One object per server."""

    def __init__(self, mock: bool, config: BatteryConfig | None = None, clock=None):
        self.mock = bool(mock)
        self.cfg = config or BatteryConfig.from_env()
        self.clock = clock or time.monotonic
        self._t0 = self.clock()
        self._motor: tuple[float, float] | None = None  # (volts, clock time)
        self._lock = threading.Lock()

    def set_mock(self, mock: bool) -> None:
        with self._lock:
            self.mock = bool(mock)

    def note_motor_volts(self, volts: float | None) -> None:
        """The battery voltage the servos just reported (motor_volts). None keeps the last one."""
        if volts is None:
            return
        with self._lock:
            self._motor = (float(volts), self.clock())

    def detail(self) -> dict:
        """The /api/battery body. source is motors, mock or unavailable."""
        with self._lock:
            now = self.clock()
            volts = age = None
            if self.mock:
                volts, source = mock_volts(now - self._t0, self.cfg), "mock"
            elif self._motor is not None and now - self._motor[1] <= MOTOR_STALE_S:
                volts, source = self._motor[0], "motors"
                age = int(round(now - self._motor[1]))
            else:
                source = "unavailable"
        cell = None if volts is None else volts / self.cfg.cells
        return {
            "source": source,
            "updated_at": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "voltage_v": _round(volts, 2),
            "cell_voltage_v": _round(cell, 3),
            "percent": None if cell is None else _round(ocv_percent(self.cfg.chemistry, cell), 1),
            "cells": int(self.cfg.cells),
            "chemistry": self.cfg.chemistry,
            "capacity_ah": _round(self.cfg.capacity_ah, 3),
            "age_s": age,
        }

    def summary(self) -> dict:
        """What the header and the dashboard show on every page."""
        body = self.detail()
        percent = None if body["percent"] is None else int(round(body["percent"]))
        return {"percent": percent, "voltage_v": body["voltage_v"], "source": body["source"]}
