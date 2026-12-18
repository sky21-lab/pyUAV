"""Mission validation, guidance limits and closed-loop waypoint replay."""

from math import radians
from types import SimpleNamespace

import numpy as np
import pytest

from app import app
from fixedwing.navigation import Mission, WaypointNavigator
from fixedwing.simulation import Scenario, run


def test_demo_follows_route():
    with app.test_client() as client:
        config = client.get("/api/config").get_json()
        preset = next(p for p in config["presets"] if p.get("mission"))
        mission = config["mission"]
        response = client.post(
            "/api/run", json={"scenario": preset["settings"], "mission": mission}
        )
        assert response.status_code == 200
        d = response.get_json()
    assert d["mission"] == mission
    assert len(d["arrivals"]) == len(mission["points"]) == 4
    assert np.all(np.diff(d["arrivals"]) > 0)
    assert all(v <= limit for _, v, limit, _ in d["tests"])
    samples = np.array(d["samples"])
    for t, p in zip(d["arrivals"], mission["points"]):
        i = np.searchsorted(samples[:, 0], t)
        # 20 Hz replay may trail the 100 Hz capture instant by up to 40 ms.
        assert np.linalg.norm(samples[i, 1:3] - p) <= mission["capture_m"] + 2
    headings = samples[:, d["columns"].index("heading_ref")]
    assert np.max(np.abs(np.diff(headings))) <= radians(0.5) + 1e-10
    assert np.ptp(samples[:, 2]) > 800


def test_capture_and_final_hold():
    scenario = Scenario(speed_step=0, height_step=0, heading_step=0)
    nav = WaypointNavigator(
        Mission(points=[[0, 100], [0, 200]], capture_m=20), scenario
    )
    t = SimpleNamespace(x=[0] * 6)
    assert nav(scenario, t, 0, [0, 0]) == (25, 100, 0)
    assert nav(scenario, t, 1, [0, 80])[2] == pytest.approx(radians(10))
    assert nav.arrivals == [1]
    final = nav(scenario, t, 5, [0, 180])
    assert nav.arrivals == [1, 5]
    assert nav(scenario, t, 6, [0, 250]) == final


def test_unreached_route():
    r = run(
        s=Scenario(duration=4, heading_step=0, speed_step=0, height_step=0),
        mission=Mission(),
    )
    assert r["arrivals"] == []
    assert ["Waypoints remaining", 4, 0, "points"] in r["tests"]


@pytest.mark.parametrize(
    "mission",
    [
        {"points": []},
        {"points": [[1, 2]] * 25},
        {"points": [[1]]},
        {"points": [[10001, 1]]},
        {"latitude": 81},
        {"longitude": -181},
        {"capture_m": 0},
        {"points": [[1, False]]},
    ],
)
def test_bad_route(mission):
    with app.test_client() as c:
        r = c.post(
            "/api/run",
            json={
                "mission": mission,
                "scenario": {"heading_step": 0, "height_step": 0, "speed_step": 0},
            },
        )
        assert r.status_code == 422


def test_reject_conflicting_reference():
    with pytest.raises(ValueError, match="level trim"):
        run(mission=Mission())
    with pytest.raises(ValueError, match="custom navigator"):
        run(mission=Mission(), navigator=lambda *args: None)
