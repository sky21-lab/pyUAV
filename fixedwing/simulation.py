"""Scenario runner. A navigator can replace the default reference provider."""

from dataclasses import asdict, dataclass

import numpy as np

from .design import Schedule, analytical, atan_wrap, linearize
from .fusion import Complementary, ErrorStateEKF, wrap
from .model import INPUTS, STATES, Aircraft, air, output, rhs, step
from .navigation import WaypointNavigator
from .sensors import IMU_HZ, MAG_HZ, SensorConfig, SensorSuite
from .trim import trim

DT = 1.0 / IMU_HZ
COLUMNS = [
    "time",
    *STATES,
    *INPUTS,
    "Va",
    "alpha",
    "beta",
    "speed_ref",
    "height_ref",
    "heading_ref",
    "wind_N",
    "wind_E",
    "wind_D",
    "saturated",
    "est_phi",
    "est_theta",
    "est_psi",
    "est_p",
    "est_q",
    "est_r",
    "err_phi",
    "err_theta",
    "err_psi",
    "acc_x",
    "acc_y",
    "acc_z",
    "gyro_x",
    "gyro_y",
    "gyro_z",
    "mag_x",
    "mag_y",
    "mag_z",
    "gps_n",
    "gps_e",
    "gps_d",
    "gps_vn",
    "gps_ve",
    "gps_vd",
    "bias_p",
    "bias_q",
    "bias_r",
    "gps_age",
]


@dataclass(frozen=True)
class Scenario:
    speed: float = 25.0
    altitude: float = 100.0
    climb: float = 0.0
    radius: float = 0.0
    speed_step: float = 3.0
    height_step: float = 15.0
    heading_step: float = 30.0
    event: float = 3.0
    duration: float = 30.0
    wind_n: float = 0.0
    wind_e: float = 0.0
    wind_d: float = 0.0
    gust_duration: float = 5.0
    elevator_pulse: float = 0.0
    effort: float = 1.0
    trials: int = 24
    mode: str = "scheduled"

    def __post_init__(self):
        if self.mode not in ("scheduled", "open"):
            raise ValueError("Select scheduled or open-loop mode")
        if not all(
            np.isfinite(v) and abs(v) <= 10000
            for k, v in asdict(self).items()
            if k != "mode"
        ):
            raise ValueError("Invalid scenario parameter")
        if not (
            12 <= self.speed <= 40
            and 12 <= self.speed + self.speed_step <= 40
            and 2 <= self.duration <= 120
            and 0 <= self.event < self.duration
            and 0.1 <= self.effort <= 10
            and 12 <= self.trials <= 150
            and int(self.trials) == self.trials
            and self.altitude > 0
            and self.gust_duration >= 0
            and abs(self.heading_step) <= 180
        ):
            raise ValueError(
                "Check speed (12–40 m/s), event time, duration, effort and trials"
            )
        if self.mode == "open" and any(
            (self.speed_step, self.height_step, self.heading_step)
        ):
            raise ValueError("Set command changes to zero for open-loop replay")


def reference(s, t, time, x):
    elapsed = max(0.0, time - s.event)

    def ramp(delta, rate):
        return np.clip(delta, -rate * elapsed, rate * elapsed)

    v = s.speed + ramp(s.speed_step, 1.0)
    height = s.altitude + s.climb * time + ramp(s.height_step, 2.0)
    yaw = t.x[5] + t.dx[5] * time + np.deg2rad(ramp(s.heading_step, 8.0))
    return v, height, yaw


def describe(sys):
    return dict(
        states=sys.state_labels,
        inputs=sys.input_labels,
        outputs=sys.output_labels,
        poles=[[p.real, p.imag] for p in sys.poles()],
        **{k: getattr(sys, k).tolist() for k in "ABCD"},
    )


def run(a=None, s=None, navigator=reference, *, sensors=None, mission=None):
    """Simulate one isolated scenario with a replaceable guidance callback."""
    if a is None:
        a = Aircraft()
    if s is None:
        s = Scenario()
    if mission is not None:
        if navigator is not reference:
            raise ValueError("Choose either waypoints or a custom navigator")
        navigator = WaypointNavigator(mission, s)
    t = trim(a, s.speed, s.climb, s.radius, s.altitude, int(s.trials))
    ctrl = (
        Schedule(a, t, s.speed + s.speed_step, s.effort, int(s.trials))
        if s.mode == "scheduled"
        else None
    )
    result = simulate_at(a, s, t, ctrl, navigator, sensors=sensors)
    if mission is not None:
        result["mission"] = asdict(mission)
        result["arrivals"] = navigator.arrivals
        missed = len(mission.points) - len(navigator.arrivals)
        result["tests"].append(["Waypoints remaining", missed, 0, "points"])
    return result


def describe_point(t):
    return {
        "x": t.x.tolist(),
        "cmd": t.cmd.tolist(),
        "dx": t.dx.tolist(),
        "y": output(t.x).tolist(),
        "residual": t.residual,
        "history": t.history,
        "speed": t.speed,
        "climb": t.climb,
        "radius": t.radius,
    }


def describe_nodes(ctrl):
    if ctrl is None:
        return []
    return [
        {
            **describe_point(n.point),
            "gain": n.gain.tolist(),
            "pole": float(max(n.poles.real)),
        }
        for n in ctrl.nodes
    ]


def simulate_at(a, s, t, ctrl=None, navigator=reference, *, sensors=None):
    """Use the supplied state, controls and controller without another optimization."""
    if (s.mode == "scheduled") != (ctrl is not None):
        raise ValueError("Controller and simulation mode do not match")
    sys = linearize(a, t)
    lng, lat = analytical(a, t)
    check = linearize(a, t, 5e-6)
    sensitivity = max(
        np.linalg.norm(getattr(sys, k) - getattr(check, k))
        / max(1.0, np.linalg.norm(getattr(sys, k)))
        for k in "ABCD"
    )
    nodes = describe_nodes(ctrl)
    lo, hi = a.bounds
    x = t.x.copy()
    cfg = SensorConfig() if sensors is None else sensors
    instruments = SensorSuite(cfg)
    estimator = (Complementary if cfg.feedback == "complementary" else ErrorStateEKF)(
        a.gravity, cfg.field
    )
    prev_cmd, prev_wind = t.cmd, np.zeros(6)
    squared_error = np.zeros(3)
    peak_error = np.zeros(3)
    last_fix = 0.0
    samples = []
    count = round(s.duration / DT)
    saturated = 0
    outside = 0
    for i in range(count + 1):
        time = i * DT
        age = time - s.event
        wind = np.zeros(6)
        if 0 <= age < s.gust_duration:
            wind[:3] = [s.wind_n, s.wind_e, s.wind_d]
        measurement = instruments.sample(i, a, x, prev_cmd, prev_wind)
        angles, rates = estimator.update(measurement, DT)
        if measurement.new_gps:
            last_fix = time
        error = wrap(angles - x[3:6])
        squared_error += error**2
        peak_error = np.maximum(peak_error, np.abs(error))
        feedback = x.copy()
        if cfg.feedback != "ideal":
            feedback[3:6] = angles
            feedback[9:12] = rates
        ref = navigator(s, t, time, feedback)
        if ctrl:
            cmd, limited = ctrl.command(feedback, wind, ref)
        else:
            cmd, limited = t.cmd.copy(), False
        if 0 <= age < 0.5:
            cmd[1] += np.deg2rad(s.elevator_pulse)
            limited |= bool(np.any((cmd < lo) | (cmd > hi)))
            cmd = np.clip(cmd, lo, hi)
        va, alpha, beta = air(x, wind)
        if (
            i < count
            and ctrl
            and not ctrl.grid[0] - 1e-6
            <= air(feedback, wind)[0]
            <= ctrl.grid[-1] + 1e-6
        ):
            outside += 1
        saturated += int(limited)
        if i % 5 == 0 or i == count:
            samples.append(
                [
                    time,
                    *x,
                    *cmd,
                    va,
                    alpha,
                    beta,
                    *ref,
                    *wind[:3],
                    int(limited),
                    *angles,
                    *rates,
                    *error,
                    *measurement.accel,
                    *measurement.gyro,
                    *measurement.mag,
                    *measurement.gps_pos,
                    *measurement.gps_vel,
                    *estimator.bias,
                    time - last_fix,
                ]
            )
        if i < count:
            x = step(a, x, cmd, wind, DT)
            prev_cmd, prev_wind = cmd, wind
    # Verify a local perturbation independently against the nonlinear derivative.
    delta = np.linspace(-1, 1, 22) * 1e-5
    actual = rhs(a, t.x + delta[:12], t.cmd + delta[12:16], delta[16:])
    local_error = np.linalg.norm(
        actual - t.dx - sys.A @ delta[:12] - sys.B @ delta[12:]
    )
    errors = [
        abs(va - ref[0]),
        abs(-x[2] - ref[1]),
        abs(np.rad2deg(atan_wrap(x[5] - ref[2]))),
    ]
    tests = [
        ["Trim residual", t.residual, 1e-6, "norm"],
        ["Jacobian step sensitivity", float(sensitivity), 1e-5, "ratio"],
        ["Local prediction error", float(local_error), 1e-6, "norm"],
        ["Final airspeed error", float(errors[0]), 0.5, "m/s"],
        ["Final altitude error", float(errors[1]), 1.0, "m"],
        ["Final heading error", float(errors[2]), 2.0, "deg"],
        ["Actuator saturation", 100 * saturated / (count + 1), 5.0, "%"],
    ]
    rms = np.rad2deg(np.sqrt(squared_error / (count + 1)))
    for axis, value, limit in zip(("Roll", "Pitch", "Yaw"), rms, (2.0, 2.0, 4.0)):
        tests.append([axis + " estimate RMS", float(value), limit, "deg"])
    if navigator is reference and ctrl:
        required = max(
            abs(s.speed_step), abs(s.height_step) / 2, abs(s.heading_step) / 8
        )
        tests.append(
            ["Command ramp remaining", max(0.0, required - (time - s.event)), 1e-8, "s"]
        )
    if ctrl:
        tests.append(
            ["Largest real pole at nodes", max(n["pole"] for n in nodes), -1e-6, "1/s"]
        )

    def with_offsets(model, state, controls):
        return dict(
            describe(model),
            offsets={"x": state, "y": state, "u": controls, "dx": [0.0] * 5},
        )

    _, alpha, beta = air(t.x)
    phi, theta, psi, u, _, _, p, q, r = t.x[3:]
    return {
        "aircraft": asdict(a),
        "sensors": asdict(cfg),
        "fusion": {
            "filter": "complementary" if cfg.feedback == "complementary" else "ekf",
            "controller_input": cfg.feedback if ctrl else "open",
            "rms_deg": rms.tolist(),
            "peak_deg": np.rad2deg(peak_error).tolist(),
            "sample_counts": instruments.counts,
            "imu_hz": IMU_HZ,
            "mag_hz": MAG_HZ,
            "rejected_mag": estimator.rejected_mag,
        },
        "scenario": asdict(s),
        "dt": DT,
        "columns": COLUMNS,
        "samples": samples,
        "tests": tests,
        "outside": outside,
        "nodes": nodes,
        "trim": describe_point(t),
        "models": {
            "full": dict(
                describe(sys),
                offsets={
                    "x": t.x.tolist(),
                    "dx": t.dx.tolist(),
                    "u": [*t.cmd, *([0.0] * 6)],
                    "y": output(t.x).tolist(),
                },
            ),
            "longitudinal": with_offsets(
                lng, [u, alpha, q, theta, -t.x[2]], t.cmd[[1, 0]].tolist()
            ),
            "lateral": with_offsets(
                lat, [beta, p, r, phi, psi], t.cmd[[2, 3]].tolist()
            ),
        },
    }
