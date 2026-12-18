from dataclasses import replace

import numpy as np
import pytest

from app import PRESETS, app
from fixedwing.design import Schedule, analytical, linearize
from fixedwing.model import Aircraft, air, loads, output, rhs, rotation, step
from fixedwing.sensors import SensorConfig
from fixedwing.simulation import Scenario, run
from fixedwing.trim import trim

A = Aircraft()


def test_frames_and_propulsion():
    R = rotation(0.1, 0.2, -0.4)
    np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-14)
    x = np.zeros(12)
    x[6] = 25
    assert air(x, (5, 0, 0, 0, 0, 0))[0] == 20
    u = [0.6, 0, 0, 0]
    assert loads(A, x, u)[0] + 0.5 * A.rho * 625 * A.S_wing * A.C_D_0 == pytest.approx(
        35.34631925
    )
    assert (loads(replace(A, thrust_scale=1.0), x, u) - loads(A, x, u))[
        0
    ] == pytest.approx(35.34631925)


@pytest.mark.parametrize(
    "speed,climb,radius",
    [(18, 0, 0), (25, 0, 0), (25, 2, 200), (25, 0, -200), (30, -1, 0), (35, 0, 0)],
)
def test_equilibrium(speed, climb, radius):
    t = trim(A, speed, climb, radius)
    assert t.residual < 1e-7
    assert min(t.history) == pytest.approx(t.residual, abs=1e-10)
    assert t.dx[2] == pytest.approx(-climb, abs=1e-7)
    assert t.dx[5] == pytest.approx(
        np.sqrt(speed**2 - climb**2) / radius if radius else 0.0
    )
    assert air(t.x)[0] == pytest.approx(speed)
    np.testing.assert_allclose(step(A, t.x, t.cmd)[6:], t.x[6:], atol=1e-8)


def test_tuning_changes_equilibrium():
    assert trim(replace(A, mass=15.0)).x[4] > trim(A).x[4]
    assert trim(replace(A, thrust_scale=1.0)).cmd[0] < trim(A).cmd[0]
    with pytest.raises(ValueError):
        trim(A, 30, 0, 10)
    with pytest.raises(ValueError):
        Aircraft(Jxz=3.0)


def test_linearized_model():
    t = trim(A)
    full = linearize(A, t)
    assert full.B.shape == (12, 10) and full.D.shape == (13, 10)
    # Independent state and control perturbations including wind feed-through.
    delta = np.random.default_rng(42).normal(size=22) * 1e-5
    x = t.x + delta[:12]
    u = t.cmd + delta[12:16]
    w = delta[16:]
    np.testing.assert_allclose(
        rhs(A, x, u, w) - t.dx, full.A @ delta[:12] + full.B @ delta[12:], atol=1e-7
    )
    np.testing.assert_allclose(
        output(x, w) - output(t.x), full.C @ delta[:12] + full.D @ delta[12:], atol=1e-7
    )
    lng, lat = analytical(A, t)
    assert lng.state_labels == ["u", "alpha", "q", "theta", "height"]
    # MATLAB reference values for the same 25 m/s state (M_u and M_w*V*cos(alpha)).
    np.testing.assert_allclose(
        lng.A[2, :2], [-0.23980312079613358, -72.48487322934265], rtol=1e-9
    )
    assert lng.input_labels == ["elevator", "throttle"]
    assert lat.state_labels == ["beta", "p", "r", "phi", "psi"]
    assert lat.input_labels == ["aileron", "rudder"]


def test_gain_interpolation_and_stability():
    s = Schedule(A, trim(A), 30.0)
    for a, b in zip(s.nodes, s.nodes[1:]):
        v = (a.point.speed + b.point.speed) / 2
        np.testing.assert_allclose(s.gain(v), (a.gain + b.gain) / 2, atol=1e-12)
        sys = linearize(A, trim(A, v))
        assert (
            np.max(np.linalg.eigvals(sys.A[2:, 2:] - sys.B[2:, :4] @ s.gain(v)).real)
            < 0
        )
    np.testing.assert_allclose(s.gain(1.0), s.nodes[0].gain)
    np.testing.assert_allclose(s.gain(100.0), s.nodes[-1].gain, atol=1e-12)


@pytest.mark.parametrize("name", PRESETS)
def test_presets(name):
    result = run(s=Scenario(**PRESETS[name]))
    assert np.isfinite(result["samples"]).all()
    assert len(result["samples"][0]) == len(result["columns"])
    failures = [t for t in result["tests"] if t[1] > t[2]]
    assert not failures, failures


def test_open_loop_and_custom_navigation():
    def guidance(s, t, time, x):
        return s.speed, s.altitude, 0.0

    out = run(
        s=Scenario(duration=5),
        navigator=guidance,
        sensors=SensorConfig(feedback="ideal"),
    )
    assert abs(out["samples"][-1][1] - 125.0) < 1e-5
    assert out["samples"][-1][2] == pytest.approx(0.0, abs=1e-6)


def test_bad_request():
    with app.test_client() as c:
        assert c.get("/").status_code == 200
        assert c.post("/api/run", json={"aircraft": {"mass": 0}}).status_code == 422
        assert (
            c.post("/api/run", json={"scenario": {"duration": 10000}}).status_code
            == 422
        )
