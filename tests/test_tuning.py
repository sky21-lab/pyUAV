"""Controller response limits, saved gains and setpoint slew rates."""

from dataclasses import asdict, replace
from math import radians

import numpy as np
import pytest

from app import app
from fixedwing.model import Aircraft
from fixedwing.navigation import Mission, WaypointNavigator
from fixedwing.operating import point_action
from fixedwing.simulation import Scenario, reference, run
from fixedwing.trim import trim
from fixedwing.tuning import Targets, measure


def test_response_definitions():
    y = -np.array([0, 0.1, 0.6, 0.9, 1.12, 1, 1, 1, 1, 1, 1])
    metrics = measure(y, [0, -0.3, 0.1], -1, 0.1)
    assert metrics == pytest.approx(
        {"rise": 0.2, "overshoot": 12, "settling": 0.5, "rejection": 0.3}
    )
    slow = measure(y[:3], [0], -1, 0.1)
    assert slow["rise"] is None and slow["settling"] is None
    assert measure(y[:-1], [0], -1, 0.1)["settling"] is None


@pytest.fixture(scope="module")
def bundle():
    point = point_action(
        "trim",
        {
            "aircraft": asdict(Aircraft()),
            "condition": {"speed": 25, "climb": 0, "radius": 0, "altitude": 100},
        },
    )
    return point_action("design", point)


@pytest.mark.parametrize(
    "spec",
    [
        Targets(),
        Targets("heading", 2, 5, 4, 0.5),
        Targets("airspeed", 1, 5, 2, 0.25),
    ],
)
def test_optimize_and_reuse(bundle, spec):
    with app.test_client() as client:
        response = client.post(
            "/api/point/tune", json={**bundle, "targets": asdict(spec)}
        )
        assert response.status_code == 200
        solution = response.get_json()
    report = solution.pop("tuning")
    assert report["weights"] and all(n["pole"] < 0 for n in solution["nodes"])
    assert report["after"]["metrics"]["rise"] < report["before"]["metrics"]["rise"]
    assert (
        report["after"]["metrics"]["rejection"]
        < report["before"]["metrics"]["rejection"]
    )
    assert len(report["after"]["step"]) == 241
    assert solution["nodes"][1]["gain"] != bundle["nodes"][1]["gain"]
    saved = point_action("load", solution)
    case = Scenario(
        speed_step=1, speed_rate=0.5, height_rate=1, heading_rate=3, duration=5
    )
    result = point_action("simulate", {**saved, "scenario": asdict(case)})
    assert result["nodes"][1]["gain"] == solution["nodes"][1]["gain"]
    assert result["scenario"]["heading_rate"] == 3
    assert {k: v for k, v, *_ in result["tests"]}["Command ramp remaining"] == 13


def test_reject_bad_targets_and_uncovered_command(bundle):
    with app.test_client() as client:
        for bad in [
            {"rise": 0},
            {"settling": 13},
            {"overshoot": -1},
            {"rejection": 0},
            {"channel": "bad"},
        ]:
            assert (
                client.post(
                    "/api/point/tune", json={**bundle, "targets": bad}
                ).status_code
                == 422
            )
    with pytest.raises(ValueError, match="inside"):
        point_action("simulate", {**bundle, "scenario": asdict(Scenario(speed_step=5))})


def test_setpoint_rate_limits():
    t = trim(Aircraft(), 25, 1, 200)
    s = Scenario(
        climb=1,
        radius=200,
        speed_step=-3,
        height_step=-6,
        heading_step=-15,
        speed_rate=0.5,
        height_rate=1,
        heading_rate=3,
    )
    for elapsed in [-1, 0, 1, 10]:
        time = s.event + elapsed
        speed, height, yaw = reference(s, t, time, None)
        assert speed == pytest.approx(25 - np.clip(0.5 * elapsed, 0, 3))
        assert height == pytest.approx(100 + time - np.clip(elapsed, 0, 6))
        assert yaw == pytest.approx(
            t.x[5] + t.dx[5] * time - radians(np.clip(3 * elapsed, 0, 15))
        )
    for key in ("speed_rate", "height_rate", "heading_rate", "waypoint_rate"):
        with pytest.raises(ValueError):
            replace(s, **{key: -1})


def test_direct_step_and_waypoint_rate():
    s = Scenario(speed_rate=0, height_rate=0, heading_rate=0, duration=4)
    t = trim(Aircraft())
    assert reference(s, t, 2.99, None) == pytest.approx((25, 100, 0))
    assert reference(s, t, 3, None) == pytest.approx((28, 115, radians(30)))
    assert ["Command ramp remaining", 0, 1e-8, "s"] in run(s=s)["tests"]
    route = Scenario(speed_step=0, height_step=0, heading_step=0, waypoint_rate=4)
    nav = WaypointNavigator(Mission(points=[[0, 200]]), route)
    assert nav(route, t, 1, [0, 0])[2] == pytest.approx(radians(4))
