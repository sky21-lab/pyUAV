"""Regression tests for the separate trim, design and simulation stages."""

from dataclasses import asdict

import numpy as np
import pytest

from app import app
from fixedwing.model import Aircraft
from fixedwing.operating import point_action


@pytest.fixture
def point():
    return point_action(
        "trim",
        {
            "aircraft": asdict(Aircraft(mass=14.2)),
            "condition": {
                "speed": 24.0,
                "altitude": 120.0,
                "climb": 1.0,
                "radius": 200.0,
            },
        },
    )


def test_open_loop_keeps_saved_commands_and_initial_heading(point, monkeypatch):
    x = point["trim"]["x"]
    x[:2] = [12.0, 18.0]
    x[5] = 0.5

    def forbidden(*args, **kwargs):
        pytest.fail("A saved point must not trigger optimization")

    monkeypatch.setattr("fixedwing.operating.trim", forbidden)
    monkeypatch.setattr("fixedwing.design.design", forbidden)
    with app.test_client() as client:
        loaded = client.post("/api/point/load", json=point).get_json()
        response = client.post("/api/point/simulate", json=loaded)
    assert response.status_code == 200
    data = response.get_json()
    assert data["samples"][0][1:13] == x
    assert data["aircraft"]["mass"] == 14.2
    assert data["samples"][-1][0] == 2.0
    assert data["samples"][-1][3] == pytest.approx(-122.0)
    assert data["samples"][-1][6] == pytest.approx(0.5 + 2 * point["trim"]["dx"][5])
    assert not data["nodes"]
    assert all(row[13:17] == point["trim"]["cmd"] for row in data["samples"])


def test_closed_loop_uses_saved_table_at_every_node(point, monkeypatch):
    bundle = point_action("design", point)
    assert len(bundle["nodes"]) >= 3

    def forbidden(*args, **kwargs):
        pytest.fail("Loading feedback must not run trim or gain design")

    monkeypatch.setattr("fixedwing.design.trim", forbidden)
    monkeypatch.setattr("fixedwing.design.design", forbidden)
    for node in bundle["nodes"]:
        restored = point_action("load", {**bundle, "trim": node})
        out = point_action(
            "simulate", {**restored, "mode": "scheduled", "duration": 3.5}
        )
        assert out["samples"][0][1:13] == node["x"]
        assert out["samples"][-1][0] == 3.5
        assert [n["gain"] for n in out["nodes"]] == [n["gain"] for n in bundle["nodes"]]
        assert all(m[1] <= m[2] for m in out["tests"])


def test_pulse_comparison(point):
    schedule = point_action("design", point)

    def replay(mode):
        r = point_action("simulate", {**schedule, "pulse": 1.0, "mode": mode})
        return np.array(r["samples"])

    op, cl = replay("open"), replay("scheduled")
    np.testing.assert_array_equal(op[0, 1:13], cl[0, 1:13])
    assert op[10, 14] - op[0, 14] == pytest.approx(np.deg2rad(1.0))
    assert np.ptp(cl[:, 13]) > 1e-4
    assert np.max(abs(cl[:, 5] - cl[0, 5])) < np.max(abs(op[:, 5] - op[0, 5]))


def test_recompute_loaded_derivatives_and_allow_open_drift(point):
    point["trim"]["cmd"][0] += 0.02
    loaded = point_action("load", point)
    assert loaded["trim"]["residual"] > 0.1
    assert point_action("simulate", loaded)["tests"][0][1] > 0.1
    with pytest.raises(ValueError, match="balanced trim"):
        point_action("design", point)


def test_reject_incomplete_or_inconsistent_controller(point):
    saved = point_action("design", point)
    with app.test_client() as c:

        def reject(obj):
            response = c.post("/api/point/simulate", json={**obj, "mode": "scheduled"})
            assert response.status_code == 422
            return response.get_json()["error"]

        assert "schedule" in reject(point)
        assert "seconds" in reject({**saved, "duration": 1})
        saved["nodes"][0]["gain"] = [[1.0]]
        assert "gain" in reject(saved)
        point["trim"]["cmd"][0] = 2.0
        assert "limits" in reject(point)
