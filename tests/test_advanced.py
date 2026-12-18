"""Check the frozen-model math independently and verify nonlinear replay."""

import numpy as np
import pytest

from app import app
from fixedwing.advanced import Advanced, hinf, lqg, sampled
from fixedwing.design import cost_matrices, design, linearize
from fixedwing.model import Aircraft
from fixedwing.operating import point_action
from fixedwing.simulation import Scenario, run
from fixedwing.trim import trim


def test_discrete_estimator_and_regulator():
    a = Aircraft()
    model = linearize(a, trim(a))
    A, B = sampled(model.A[2:, 2:], model.B[2:, :4])
    Q, R = cost_matrices(1)
    K, L, radius = lqg(A, B, Q, R, 1)
    assert radius < 1 and np.max(np.abs(np.linalg.eigvals(A - B @ K))) < 1
    _, slower, _ = lqg(A, B, Q, R, 3)
    assert np.trace(slower) < np.trace(L)
    assert np.linalg.norm(L) > 0
    assert np.linalg.norm(K - design(a, trim(a)).gain) > 1e-4


def test_hinf_wind_gain_and_large_gamma_limit():
    a = Aircraft()
    t = trim(a)
    model = linearize(a, t)
    A, B, E = model.A[2:, 2:], model.B[2:, :4], model.B[2:, 4:7]
    Q, R = cost_matrices(1)
    K, gamma, residual = hinf(A, B, E, Q, R, 1.25)
    assert residual < 1e-8
    for omega in np.r_[0, np.geomspace(0.0001, 1e4, 71)]:
        response = np.linalg.solve(1j * omega * np.eye(10) - A + B @ K, E)
        energy = response.conj().T @ (Q + K.T @ R @ K) @ response
        assert np.linalg.eigvalsh(energy).max() < gamma**2
    relaxed, _, _ = hinf(A, B, E, Q, R, 1000)
    np.testing.assert_allclose(relaxed, design(a, t).gain, atol=1e-5)


@pytest.mark.parametrize("mode", ["hinf", "lqg"])
def test_save_restore_and_compare(mode):
    s = Scenario(mode=mode, duration=6, wind_e=2, lqg_noise=1.5, hinf_margin=1.3)
    result = run(s=s)
    info = result["advanced"]
    assert info["mode"] == mode
    assert all(0 < row["control_radius"] < 1 for row in info["diagnostics"])
    restored = point_action("load", result)
    assert restored["advanced"]["scale"] == info["scale"]
    replay = point_action("simulate", {**restored, "scenario": result["scenario"]})
    np.testing.assert_allclose(replay["samples"], result["samples"], atol=1e-8)
    comparison = point_action("tune", restored)
    assert comparison["tuning"]["controller"] == mode
    assert comparison["tuning"]["before"] != comparison["tuning"]["after"]
    assert comparison["nodes"] == restored["nodes"]
    restored["nodes"][0]["gain"][0][0] += 0.001
    with pytest.raises(ValueError):
        point_action("load", restored)


def test_lqg_corrects_measurements_and_wraps_heading():
    a = Aircraft()
    t = trim(a)
    ctrl = Advanced(a, t, 25, 1, 24, "lqg", 1)
    ctrl.observe(t.x, t.cmd, np.zeros(6))
    measurement = t.x.copy()
    measurement[5] += 2 * np.pi + 0.02
    estimate = ctrl.observe(measurement, t.cmd, np.zeros(6))
    assert 0 < estimate[5] - t.x[5] < 0.02


def test_advanced_limits():
    with app.test_client() as client:
        for mode, key, value in [("hinf", "hinf_margin", 1), ("lqg", "lqg_noise", -1)]:
            response = client.post(
                "/api/run", json={"scenario": {"mode": mode, key: value}}
            )
            assert response.status_code == 422
