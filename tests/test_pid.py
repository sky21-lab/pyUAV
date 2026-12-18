"""Controller state, PID tuning and saved-run behavior."""

from dataclasses import asdict, replace

import numpy as np
import pytest

from app import app
from fixedwing.model import CALM, Aircraft
from fixedwing.operating import point_action
from fixedwing.pid import PID, PIDGains
from fixedwing.simulation import Scenario, run
from fixedwing.trim import trim
from fixedwing.tuning import Targets


def test_trim_and_controller_reset():
    a = Aircraft()
    t = trim(a, 25, 1, 200)
    pid = PID(a, t, PIDGains())
    ref = (25, 100, t.x[5])
    u, limited = pid.command(t.x, CALM, ref)
    np.testing.assert_allclose(u, t.cmd, atol=1e-8)
    assert not limited
    for _ in range(100):
        u, limited = pid.command(t.x, CALM, (40, 500, 2 * np.pi - 0.1))
        assert np.all(pid.lo <= u) and np.all(u <= pid.hi)
    assert pid.state[1] == 0
    assert u[2] < t.cmd[2]
    pid.reset()
    np.testing.assert_allclose(pid.command(t.x, CALM, ref)[0], t.cmd, atol=1e-8)


def test_manual_pid_uses_entered_gains_and_replays_without_lqr(monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail("PID must not design an LQR schedule")

    monkeypatch.setattr("fixedwing.simulation.Schedule", forbidden)
    pid = replace(PIDGains(), pitch=(3.0, 0.3, 0.6))
    result = run(s=Scenario(mode="pid", duration=8), pid=pid)
    assert result["pid"] == asdict(pid)
    assert not result["nodes"]
    assert np.isfinite(result["samples"]).all()
    point = point_action("load", result)
    assert point["pid"] == asdict(pid)
    test = point_action("simulate", {**point, "mode": "pid", "pulse": 1})
    assert test["pid"] == asdict(pid)
    assert test["point_test"]
    repeat = point_action("simulate", {**point, "scenario": result["scenario"]})
    np.testing.assert_allclose(result["samples"], repeat["samples"], atol=1e-9)


@pytest.mark.parametrize(
    "spec",
    [
        Targets(),
        Targets("heading", 2, 5, 4, 0.5),
        Targets("airspeed", 1, 5, 2, 0.25),
    ],
)
def test_pid_optimization(spec):
    result = run(s=Scenario(mode="optimized_pid", duration=8), targets=spec)
    report = result["tuning"]
    assert report["controller"] == "pid"
    assert result["pid"][spec.channel] != result["initial_pid"][spec.channel]
    for metric in ("rise", "overshoot", "rejection"):
        assert report["after"]["metrics"][metric] < report["before"]["metrics"][metric]
    assert report["after"]["metrics"]["settling"] is not None
    manual = run(s=Scenario(mode="pid", duration=8), pid=PIDGains(**result["pid"]))
    np.testing.assert_allclose(result["samples"], manual["samples"])


def test_flight_command_modes():
    with app.test_client() as client:
        for bad in ([1, -1, 0], [1, 1], [True, 1, 1], ["x", 0, 1]):
            r = client.post(
                "/api/run", json={"scenario": {"mode": "pid"}, "pid": {"pitch": bad}}
            )
            assert r.status_code == 422
        r = client.post(
            "/api/run",
            json={
                "scenario": {"mode": "optimized", "duration": 5},
                "targets": {"rise": 1.4},
            },
        )
        data = r.get_json()
        assert data["tuning"]["controller"] == "lqr"
        assert data["tuning"]["targets"]["rise"] == 1.4
        assert data["nodes"] and "pid" not in data
        assert data["tuning"]["weights"]
        assert (
            client.post(
                "/api/run", json={"scenario": {"mode": "pid"}, "targets": {}}
            ).status_code
            == 422
        )
