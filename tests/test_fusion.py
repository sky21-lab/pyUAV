"""Sensor physics, simulator integration and estimator regressions."""

from dataclasses import replace

import numpy as np
import pytest

from app import app
from fixedwing.design import Feedback
from fixedwing.fusion import Complementary, ErrorStateEKF
from fixedwing.model import Aircraft, rotation
from fixedwing.sensors import (
    G0,
    MPU6050,
    QMC5883P,
    Measurements,
    SensorConfig,
    SensorSuite,
)
from fixedwing.simulation import Scenario, run
from fixedwing.trim import trim

CLEAN = SensorConfig(noise=0.0, gyro_x=0.0, gyro_y=0.0, gyro_z=0.0, accel_bias_mg=0.0)


def test_scales_and_axes():
    rng = np.random.default_rng(42)
    a, g = MPU6050(CLEAN, rng).sample(
        np.array([0.0, -G0, 8 * G0]), np.deg2rad([10.0, -5.0, 600.0])
    )
    assert a[1] == pytest.approx(-G0)
    assert a[2] == pytest.approx(32767 / 8192 * G0)
    np.testing.assert_allclose(np.rad2deg(g), [10, -5, 500], atol=0.01)
    cfg = replace(CLEAN, inclination=0.0, declination=0.0)
    field = QMC5883P(cfg, rng).sample(rotation(0, 0, np.pi / 2))
    np.testing.assert_allclose(field, [0, -cfg.field_ut, 0])


def test_specific_force_and_navigation_frame():
    a = Aircraft()
    point = trim(a)
    x = point.x.copy()
    x[5] = np.pi / 2
    m = SensorSuite(CLEAN).sample(0, a, x, point.cmd, np.zeros(6))
    R = rotation(*x[3:6])
    np.testing.assert_allclose(R @ m.accel, [0.0, 0.0, -a.gravity], atol=0.002)
    np.testing.assert_allclose(m.gps_vel, [0.0, 25.0, 0.0], atol=0.01)
    np.testing.assert_allclose(m.gps_pos, [0.0, 0.0, -100.0])
    np.testing.assert_allclose(m.mag, R.T @ CLEAN.field, atol=0.004)


@pytest.mark.parametrize("hz", [1, 5])
def test_multirate_sampling(hz):
    a = Aircraft()
    point = trim(a)
    hw = SensorSuite(SensorConfig(gps_hz=hz))
    previous = None
    for tick in range(101):
        m = hw.sample(tick, a, point.x, point.cmd, np.zeros(6))
        assert m.new_gps == (tick % (100 // hz) == 0)
        assert m.new_mag == (tick % 2 == 0)
        if previous is not None and not m.new_gps:
            np.testing.assert_array_equal(m.gps_vel, previous.gps_vel)
        previous = m
    assert hw.counts == {"imu": 101, "mag": 51, "gps": hz + 1}


@pytest.mark.parametrize("algorithm", [Complementary, ErrorStateEKF])
def test_sensor_only_alignment_and_mag_gate(algorithm):
    expected = np.deg2rad([20, -10, 175])
    R = rotation(*expected)
    m = Measurements(
        -9.81 * R[2],
        np.zeros(3),
        R.T @ CLEAN.field,
        np.zeros(3),
        np.array([3.0, 24.0, 0.0]),
        True,
        True,
    )
    fusion = algorithm(9.81, CLEAN.field)
    angles, _ = fusion.update(m, 0.01)
    np.testing.assert_allclose(angles, expected, atol=1.0e-9)
    angles, _ = fusion.update(replace(m, mag=m.mag * 5), 0.01)
    assert fusion.rejected_mag == 1
    np.testing.assert_allclose(angles, expected, atol=1.0e-9)


@pytest.mark.parametrize("algorithm", ["ekf", "complementary", "ideal"])
def test_feedback_path(monkeypatch, algorithm):
    received = []
    original = Feedback.command

    def spy(self, x, wind, reference):
        received.append(x.copy())
        return original(self, x, wind, reference)

    monkeypatch.setattr(Feedback, "command", spy)
    out = run(s=Scenario(duration=4), sensors=SensorConfig(feedback=algorithm))
    rows = np.array(out["samples"])

    def columns(names):
        return rows[:, [out["columns"].index(k) for k in names.split()]]

    truth = columns("phi theta psi p q r")
    estimated = columns("est_phi est_theta est_psi est_p est_q est_r")
    inputs = np.array(received)[::5, [3, 4, 5, 9, 10, 11]]
    np.testing.assert_allclose(inputs, truth if algorithm == "ideal" else estimated)
    assert not np.allclose(estimated, truth)
    assert out["fusion"]["controller_input"] == algorithm


@pytest.mark.parametrize("feedback", ["ekf", "complementary"])
def test_gps_aided_turn_and_wrap(feedback):
    s = Scenario(
        duration=30, radius=180, climb=1, speed_step=0, height_step=0, heading_step=0
    )
    out = run(s=s, sensors=SensorConfig(feedback=feedback))
    assert out["samples"][-1][6] > np.pi
    assert max(out["fusion"]["rms_deg"]) < 2.0
    assert max(out["fusion"]["peak_deg"]) < 5.0
    assert out["fusion"]["sample_counts"]["gps"] == 151


def test_reproducibility_and_api_validation():
    with app.test_client() as c:
        config = c.get("/api/config").get_json()
        assert config["sensors"]["feedback"] == "ekf"
        assert c.post("/api/run", json={"sensors": {"gps_hz": 7}}).status_code == 422

        def replay(seed):
            response = c.post(
                "/api/run",
                json={"scenario": {"duration": 4}, "sensors": {"seed": seed}},
            )
            assert response.status_code == 200
            return response.get_json()["samples"]

        first = replay(123)
        assert first == replay(123)
        assert first != replay(124)
