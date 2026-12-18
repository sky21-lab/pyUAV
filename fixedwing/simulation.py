"""Scenario runner. A navigator can replace the default reference provider."""

from dataclasses import asdict, dataclass

import numpy as np

from .advanced import Advanced
from .design import Schedule, analytical, atan_wrap, linearize
from .fusion import Complementary, ErrorStateEKF, wrap
from .model import INPUTS, STATES, Aircraft, air, output, rhs, step
from .navigation import WaypointNavigator
from .pid import PID, PIDGains, PIDSchedule, PID_MODES, SCHEDULED_PID_MODES, LOOPS
from .runway import Runway
from .sensors import DT, IMU_HZ, MAG_HZ, SensorConfig, SensorSuite
from .trim import trim
from .tuning import Targets, tune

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
    profile: str = "flight"
    cruise_time: float = 10.0
    speed_rate: float = 1.0
    height_rate: float = 2.0
    heading_rate: float = 8.0
    waypoint_rate: float = 10.0
    lqg_noise: float = 1.0
    hinf_margin: float = 1.25

    def __post_init__(self):
        if self.mode not in (
            "scheduled",
            "optimized",
            *PID_MODES,
            "lqg",
            "hinf",
            "open",
        ):
            raise ValueError("Select a supported flight controller")
        for rate in (
            self.speed_rate,
            self.height_rate,
            self.heading_rate,
            self.waypoint_rate,
        ):
            if type(rate) not in (float, int) or not (
                rate == 0 or 0.001 <= rate <= 10000
            ):
                raise ValueError(
                    "Use setpoint rates from 0.001 to 10000, or zero for unlimited"
                )
        if not all(
            np.isfinite(v) and abs(v) <= 10000
            for k, v in asdict(self).items()
            if k not in ("mode","profile")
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
        if self.profile not in ("flight","takeoff","landing","full"):
            raise ValueError("Choose flight, takeoff, landing or full profile")
        if self.profile != "flight":
            if self.mode not in SCHEDULED_PID_MODES:
                raise ValueError("Runway profiles require gain-scheduled PID")
            if any((self.climb,self.radius,self.heading_step,self.height_step,self.wind_n,self.wind_e,self.wind_d,self.elevator_pulse)) or (self.profile=="landing" and self.speed_step):
                raise ValueError("Use straight level trim, still air and no extra steps or pulses for runway profiles")
            if self.altitude <= 3 or not 0 < self.cruise_time <= 120:
                raise ValueError("Use altitude above 3 m and cruise duration in (0,120] s")
        if self.mode == "open" and any(
            (self.speed_step, self.height_step, self.heading_step)
        ):
            raise ValueError("Set command changes to zero for open-loop replay")


def reference(s, t, time, x):
    elapsed = time - s.event

    def ramp(delta, rate):
        if elapsed < 0:
            return 0.0
        if rate == 0:
            return delta
        return np.clip(delta, -rate * elapsed, rate * elapsed)

    v = s.speed + ramp(s.speed_step, s.speed_rate)
    height = s.altitude + s.climb * time + ramp(s.height_step, s.height_rate)
    yaw = t.x[5] + t.dx[5] * time + np.deg2rad(ramp(s.heading_step, s.heading_rate))
    return v, height, yaw


def describe(sys):
    return dict(
        states=sys.state_labels,
        inputs=sys.input_labels,
        outputs=sys.output_labels,
        poles=[[p.real, p.imag] for p in sys.poles()],
        **{k: getattr(sys, k).tolist() for k in "ABCD"},
    )


def run(
    a=None,
    s=None,
    navigator=reference,
    *,
    sensors=None,
    mission=None,
    targets=None,
    pid=None,
):
    """Simulate one isolated scenario with a replaceable guidance callback."""
    if a is None:
        a = Aircraft()
    if s is None:
        s = Scenario()
    optimizing = s.mode in ("optimized", "optimized_pid","optimized_scheduled_pid")
    use_pid = s.mode in PID_MODES
    if targets is not None and not optimizing:
        raise ValueError("Select an optimized controller to use response targets")
    if pid is not None and not use_pid:
        raise ValueError("Select PID to use PID gains")
    if mission is not None:
        if navigator is not reference:
            raise ValueError("Choose either waypoints or a custom navigator")
        navigator = WaypointNavigator(mission, s)
    t = trim(a, s.speed, s.climb, s.radius, s.altitude, int(s.trials))
    ctrl = None
    if use_pid:
        if pid is None:
            pid = PIDSchedule.default() if s.mode in SCHEDULED_PID_MODES else PIDGains()
        if not isinstance(pid,PIDSchedule if s.mode in SCHEDULED_PID_MODES else PIDGains):
            raise ValueError("PID gains do not match selected mode")
        ctrl = PID(a, t, pid)
    elif s.mode in ("lqg", "hinf"):
        scale = s.lqg_noise if s.mode == "lqg" else s.hinf_margin
        ctrl = Advanced(
            a, t, s.speed + s.speed_step, s.effort, int(s.trials), s.mode, scale
        )
    elif s.mode != "open":
        ctrl = Schedule(a, t, s.speed + s.speed_step, s.effort, int(s.trials))
    if optimizing:
        ctrl, report = tune(a, t, ctrl, targets or Targets(), s.effort,trials=int(s.trials))
    result = simulate_at(a, s, t, ctrl, navigator, sensors=sensors)
    if use_pid:
        result["initial_pid"] = asdict(pid)
    if optimizing:
        result["tuning"] = report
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
    if ctrl is None or isinstance(ctrl, PID):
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
    if (s.mode != "open") != (ctrl is not None) or (
        (s.mode in PID_MODES) != isinstance(ctrl, PID)
    ):
        raise ValueError("Controller and simulation mode do not match")
    if isinstance(ctrl, PID):
        if ctrl.scheduled != (s.mode in SCHEDULED_PID_MODES):
            raise ValueError("PID gains do not match selected mode")
        ctrl.reset()
    if isinstance(ctrl, Advanced):
        if s.mode != ctrl.mode:
            raise ValueError("Advanced controller and simulation mode do not match")
        ctrl.estimate = None
    elif s.mode in ("lqg", "hinf"):
        raise ValueError("Advanced controller required for this mode")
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
    scheduled_pid = s.mode in SCHEDULED_PID_MODES
    runway = None
    if s.profile != "flight":
        if navigator is not reference:
            raise ValueError("Runway profiles provide their own navigation")
        runway = Runway(s,t,x,ctrl)
    columns = COLUMNS
    if scheduled_pid:
        columns = COLUMNS + ["pid_speed"] + [f"{loop}_{term}" for loop in LOOPS for term in ("kp","ki","kd")]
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
        ground = runway is not None and runway.accel is not None
        measurement = instruments.sample(i, a, x, prev_cmd, prev_wind,ground_accel=runway.accel if ground else None)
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
        if s.mode == "lqg":
            feedback = ctrl.observe(feedback, prev_cmd, prev_wind)
        if runway:
            ref,cmd,limited = runway.command(time,x,feedback,ctrl,wind)
        else:
            ref = navigator(s, t, time, feedback)
        if not runway and ctrl:
            cmd, limited = ctrl.command(feedback, wind, ref)
        elif not runway:
            cmd, limited = t.cmd.copy(), False
        if 0 <= age < 0.5:
            cmd[1] += np.deg2rad(s.elevator_pulse)
            limited |= bool(np.any((cmd < lo) | (cmd > hi)))
            cmd = np.clip(cmd, lo, hi)
        va, alpha, beta = (0.,0.,0.) if ground and np.linalg.norm(x[6:9]) < 1e-5 else air(x, wind)
        if (
            i < count
            and (nodes or scheduled_pid) and not ground
            and not ctrl.grid[0] - 1e-6
            <= (ctrl.state[5] if scheduled_pid else air(feedback, wind)[0])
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
                    *([ctrl.state[5],*ctrl.coefficients.flat] if scheduled_pid and (not runway or runway.phase not in ("rollout","stopped")) else ([0.]*16 if scheduled_pid else [])),
                ]
            )
        if i < count:
            x = runway.advance(a,x,cmd,wind,(i+1)*DT) if runway else step(a, x, cmd, wind, DT)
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
    if runway:
        profile = runway.report(tests)
    elif navigator is reference and ctrl:
        required = max(
            abs(delta) / rate if rate else 0.0
            for delta, rate in (
                (s.speed_step, s.speed_rate),
                (s.height_step, s.height_rate),
                (s.heading_step, s.heading_rate),
            )
        )
        tests.append(
            ["Command ramp remaining", max(0.0, required - (time - s.event)), 1e-8, "s"]
        )
    if nodes:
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
        "columns": columns,
        **({"runway":profile} if runway else {}),
        "samples": samples,
        "tests": tests,
        "outside": outside,
        "nodes": nodes,
        **({"advanced": ctrl.describe()} if isinstance(ctrl, Advanced) else {}),
        **({"pid": asdict(ctrl.gains)} if isinstance(ctrl, PID) else {}),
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
