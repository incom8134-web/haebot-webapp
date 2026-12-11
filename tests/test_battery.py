"""Battery percent from the servos' supply voltage, and /api/battery."""
import re

import pytest
from fastapi.testclient import TestClient

from robot_server.base import MockBase
from robot_server.battery import (
    API_FIELDS,
    OCV_TABLES,
    BatteryConfig,
    BatteryMonitor,
    motor_volts,
    ocv_percent,
    ocv_volts,
)
from robot_server.config import Config
from robot_server.main import create_app

_UPDATED = re.compile(r"^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}Z$")


def test_ocv_table_round_trip_and_chemistry_names():
    for chem in ("lipo", "li-ion", "lifepo4"):
        for pct in (0, 10, 50, 76, 100):
            if any(p == pct for _, p in OCV_TABLES[chem]):
                assert ocv_percent(chem, ocv_volts(chem, pct)) == pytest.approx(pct, abs=0.01)
    assert ocv_percent("li-ion", 2.5) == 0
    assert ocv_percent("li-ion", 4.5) == 100
    assert ocv_volts("Li-Ion", 50) == pytest.approx(ocv_volts("li-ion", 50))
    assert ocv_volts("LiFePO4", 50) < ocv_volts("li-ion", 50)


def test_the_robots_pack_is_the_default():
    cfg = BatteryConfig.from_env()
    assert (cfg.chemistry, cfg.cells, cfg.capacity_ah) == ("li-ion", 3, 45.0)
    # 3-cell lithium-ion: 12.6 V full, about 10.4 V nearly empty.
    assert ocv_percent(cfg.chemistry, 12.6 / 3) == 100
    assert ocv_percent(cfg.chemistry, 10.4 / 3) < 10


def test_motor_volts_is_the_median_of_the_powered_servos():
    boards = {
        "base": {"state": "ok", "servos": {"7": {"v": 10.2}, "8": {"v": 10.4}, "9": {"v": 10.4}}},
        "right_follower": {"state": "ok", "servos": {"1": {"v": 10.5}, "2": {"v": 0.0}}},  # 0 V: no power
        "left_leader": {"state": "missing"},
    }
    assert motor_volts(boards) == pytest.approx(10.4)
    glitch = {"base": {"servos": {"7": {"v": 10.4}, "8": {"v": 10.4}, "9": {"v": 3.1}}}}
    assert motor_volts(glitch) == pytest.approx(10.4)  # one wrong servo does not move it
    assert motor_volts({"base": {"state": "busy"}}) is None
    assert motor_volts({}) is None


def test_the_percent_follows_the_latest_motor_reading_until_it_is_too_old():
    clock = {"t": 100.0}
    mon = BatteryMonitor(False, config=BatteryConfig("li-ion", 3, 45.0), clock=lambda: clock["t"])
    assert mon.detail()["source"] == "unavailable"
    assert mon.summary() == {"percent": None, "voltage_v": None, "source": "unavailable"}
    mon.note_motor_volts(None)  # nothing read: nothing changes
    assert mon.detail()["source"] == "unavailable"
    mon.note_motor_volts(11.4)
    clock["t"] += 30
    body = mon.detail()
    assert set(body) == set(API_FIELDS)
    assert body["source"] == "motors"
    assert body["voltage_v"] == pytest.approx(11.4)
    assert body["cell_voltage_v"] == pytest.approx(3.8)
    assert body["percent"] == pytest.approx(ocv_percent("li-ion", 3.8), abs=0.1)
    assert body["age_s"] == 30
    assert _UPDATED.match(body["updated_at"])
    assert mon.summary() == {"percent": round(ocv_percent("li-ion", 3.8)), "voltage_v": 11.4, "source": "motors"}
    clock["t"] += 1801
    assert mon.detail()["source"] == "unavailable"  # too old to show


def test_mock_is_a_pack_near_76_percent():
    clock = {"t": 0.0}
    mon = BatteryMonitor(True, config=BatteryConfig("li-ion", 3, 45.0), clock=lambda: clock["t"])
    first = mon.detail()
    assert first["source"] == "mock"
    assert first["percent"] == pytest.approx(76.0, abs=0.2)
    assert first["age_s"] is None
    clock["t"] = 3.0
    assert mon.detail()["voltage_v"] != first["voltage_v"]


def _login(client, pin="4321"):
    r = client.post("/api/login", json={"pin": pin}, headers={"origin": "http://testserver"})
    assert r.status_code == 200, r.text


def test_api_battery_shape_and_pages_link_to_it(monkeypatch):
    monkeypatch.setenv("KIRO_BATT_CHEMISTRY", "lifepo4")
    monkeypatch.setenv("KIRO_BATT_CELLS", "4")
    monkeypatch.setenv("KIRO_BATT_CAPACITY_AH", "8")
    with TestClient(create_app(Config(pin="4321", backend="mock"), MockBase())) as client:
        assert client.get("/api/battery").status_code == 401
        _login(client)
        body = client.get("/api/battery").json()
        assert set(body) == set(API_FIELDS)
        assert body["source"] == "mock"
        assert (body["chemistry"], body["cells"], body["capacity_ah"]) == ("lifepo4", 4, 8)
        assert 0 <= body["percent"] <= 100
        assert body["voltage_v"] > 0
        with client.websocket_connect("/ws?name=Battery") as ws:
            for _ in range(30):
                msg = ws.receive_json()
                if msg.get("t") == "robot":
                    break
            else:
                raise AssertionError("robot snapshot not received")
        icon = msg["battery"]
        assert set(icon) == {"percent", "voltage_v", "source"}
        assert icon["source"] == "mock"
        assert isinstance(icon["percent"], int)
        for path in ("/", "/dashboard.html", "/studio.html", "/battery.html"):
            page = client.get(path).text
            assert 'href="battery.html"' in page
        assert 'data-i18n="bat.manage"' in client.get("/battery.html").text
