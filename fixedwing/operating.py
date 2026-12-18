"""Persist and replay a still-air operating point independently of scenario design."""

from dataclasses import asdict

import numpy as np

from .advanced import Advanced
from .design import Feedback, Node, Schedule, linearize
from .model import Aircraft, air, rhs
from .pid import PID, parse_pid
from .sensors import SensorConfig
from .simulation import Scenario, describe_nodes, describe_point, simulate_at
from .trim import Trim, trim
from .tuning import Targets, tune

FORMAT = "pyUAV.point.v1"


def _array(value, shape, label):
    arr = np.asarray(value, dtype=float)
    if arr.shape != shape or not np.isfinite(arr).all():
        raise ValueError(f"{label} must have shape {shape} and finite values")
    return arr


def restore(a, record):
    """Only trust state and command inputs. Recompute the dynamics and residual."""
    if not isinstance(record, dict):
        raise TypeError("A point requires state x and controls cmd")
    x = _array(record.get("x"), (12,), "State x")
    u = _array(record.get("cmd"), (4,), "Controls cmd")
    lo, hi = a.bounds
    if np.any(u < lo) or np.any(u > hi):
        raise ValueError("Controls exceed the aircraft limits")
    if x[2] >= 0 or abs(x[4]) >= 1.55 or x[6] <= 0:
        raise ValueError(
            "Expected positive height, forward velocity and nonsingular pitch"
        )
    dx = rhs(a, x, u)
    measured = air(x)[0]
    speed = float(record.get("speed", measured))
    climb = float(record.get("climb", -dx[2]))
    radius = float(record.get("radius", 0.0))
    if not 12 <= speed <= 40 or abs(speed - measured) > 1e-6:
        raise ValueError(
            "Point airspeed must agree with the state and be within 12–40 m/s"
        )
    if not abs(climb) < speed or not np.isfinite(radius):
        raise ValueError("Invalid climb rate or radius")
    history = np.asarray(record.get("history", []), dtype=float)
    if history.ndim != 1 or history.size > 500 or not np.isfinite(history).all():
        raise ValueError("Invalid trim trial history")
    return Trim(x, u, dx, tuple(history), speed, climb, radius)


def _require_trim(t):
    yaw_rate = np.sqrt(t.speed**2 - t.climb**2) / t.radius if t.radius else 0.0
    if (
        max(
            t.residual,
            abs(t.dx[2] + t.climb),
            abs(t.dx[3]),
            abs(t.dx[4]),
            abs(t.dx[5] - yaw_rate),
        )
        > 1e-6
    ):
        raise ValueError(
            "Controller design requires a balanced trim. Check the open-loop drift or solve trim again."
        )


def restore_feedback(a, point, records):
    """Validate the saved table on the loaded aircraft without re-designing K."""
    if not isinstance(records, list) or not 2 <= len(records) <= 12:
        raise ValueError("Load a complete gain schedule or design one first")
    nodes = []
    matched = False
    for row in records:
        t = restore(a, row)
        _require_trim(t)
        if nodes and t.speed <= nodes[-1].point.speed:
            raise ValueError("Schedule speeds must be strictly increasing")
        if (t.climb, t.radius, t.x[2]) != (point.climb, point.radius, point.x[2]):
            raise ValueError("All design points must share altitude, climb and radius")
        if t.speed == point.speed:
            matched = np.array_equal(t.x, point.x) and np.array_equal(t.cmd, point.cmd)
        gain = _array(row.get("gain"), (4, 10), "Feedback gain")
        sys = linearize(a, t)
        poles = np.linalg.eigvals(sys.A[2:, 2:] - sys.B[2:, :4] @ gain)
        if max(poles.real) >= 0:
            raise ValueError(f"Unstable feedback at {t.speed:g} m/s")
        nodes.append(Node(t, gain, poles))
    if not matched:
        raise ValueError("Selected point does not match the saved gain schedule")
    return Feedback(a, nodes)


def snapshot(a, t, ctrl, effort, trials, sensors):
    return {
        "format": FORMAT,
        "sensors": asdict(sensors),
        "aircraft": asdict(a),
        "trim": describe_point(t),
        "nodes": describe_nodes(ctrl),
        **({"advanced": ctrl.describe()} if isinstance(ctrl, Advanced) else {}),
        **({"pid": asdict(ctrl.gains)} if isinstance(ctrl, PID) else {}),
        "effort": effort,
        "trials": trials,
    }


def point_action(action, data):
    if data.get("format", FORMAT) != FORMAT:
        raise ValueError("Unrecognized operating point format")
    aircraft = data.get("aircraft")
    if not isinstance(aircraft, dict) or set(aircraft) != set(asdict(Aircraft())):
        raise ValueError("A complete aircraft configuration is required")
    a = Aircraft(**aircraft)
    sensors = SensorConfig(**data.get("sensors", {}))
    effort = float(data.get("effort", 1.0))
    trials = float(data.get("trials", 24))
    if not 0.1 <= effort <= 10 or not 12 <= trials <= 150 or not trials.is_integer():
        raise ValueError("Check LQR control cost and Optuna trial cap")
    trials = int(trials)
    if "advanced" in data and (not isinstance(data["advanced"], dict) or "pid" in data):
        raise ValueError("Check advanced controller settings")
    if action == "trim":
        condition = data.get("condition")
        if not isinstance(condition, dict) or set(condition) != {
            "speed",
            "altitude",
            "climb",
            "radius",
        }:
            raise ValueError("Supply the four trim conditions")
        if not 12 <= condition["speed"] <= 40:
            raise ValueError("Use a trim airspeed between 12 and 40 m/s")
        point = trim(a, **condition, trials=trials)
        ctrl = PID(a, point, parse_pid(data["pid"])) if "pid" in data else None
        if "advanced" in data:
            spec = data["advanced"]
            ctrl = Advanced(
                a,
                point,
                point.speed,
                effort,
                trials,
                spec.get("mode"),
                spec.get("scale"),
            )
        return snapshot(a, point, ctrl, effort, trials, sensors)

    point = restore(a, data.get("trim"))
    pid = None
    advanced = None
    if "advanced" in data:
        spec = data["advanced"]
        previous = restore_feedback(a, point, data.get("nodes"))
        advanced = Advanced(
            a,
            point,
            point.speed,
            effort,
            trials,
            spec.get("mode"),
            spec.get("scale"),
            points=[n.point for n in previous.nodes],
        )
        if any(
            not np.allclose(old.gain, new.gain, rtol=1e-6, atol=1e-8)
            for old, new in zip(previous.nodes, advanced.nodes)
        ):
            raise ValueError(
                "Saved gains do not match the advanced controller settings"
            )
    if "pid" in data:
        if data.get("nodes"):
            raise ValueError("Choose either a PID controller or a gain table")
        _require_trim(point)
        pid = PID(a, point, parse_pid(data["pid"]))
    if action == "tune":
        _require_trim(point)
        targets = Targets(**data["targets"]) if "targets" in data else Targets()
        baseline = (
            advanced
            or pid
            or (
                restore_feedback(a, point, data["nodes"])
                if data.get("nodes")
                else Schedule(a, point, point.speed, effort, trials)
            )
        )
        ctrl, report = tune(a, point, baseline, targets, effort,trials=trials)
        return {**snapshot(a, point, ctrl, effort, trials, sensors), "tuning": report}
    if action == "design":
        _require_trim(point)
        ctrl = Schedule(a, point, point.speed, effort, trials)
        return snapshot(a, point, ctrl, effort, trials, sensors)
    if action == "load":
        ctrl = advanced or (
            restore_feedback(a, point, data["nodes"]) if data.get("nodes") else pid
        )
        return snapshot(a, point, ctrl, effort, trials, sensors)
    if action != "simulate":
        raise ValueError("Unknown operating point action")
    if "scenario" in data:
        # Replay the sidebar commands with the selected point and its saved gains.
        ctrl = advanced or pid or restore_feedback(a, point, data.get("nodes"))
        settings = dict(data["scenario"])
        settings.update(
            speed=point.speed,
            altitude=-point.x[2],
            climb=point.climb,
            radius=point.radius,
            effort=effort,
            trials=trials,
            mode=("scheduled_pid" if pid.scheduled else "pid") if pid else "scheduled",
        )
        if advanced:
            settings.update(advanced.settings())
        scenario = Scenario(**settings)
        if (
            not pid
            and not ctrl.grid[0] <= point.speed + scenario.speed_step <= ctrl.grid[-1]
        ):
            raise ValueError("Keep the commanded speed inside the saved gain schedule")
        return simulate_at(a, scenario, point, ctrl, sensors=sensors)
    mode = data.get("mode", "open")
    if pid and pid.scheduled and mode=="pid":
        mode="scheduled_pid"
    duration = float(data.get("duration", 2))
    pulse = float(data.get("pulse", 0))
    if not 2 <= duration <= 120 or not abs(pulse) <= 10:
        raise ValueError("Use 2–120 seconds and an elevator pulse within ±10 degrees")
    s = Scenario(
        speed=point.speed,
        altitude=-point.x[2],
        climb=point.climb,
        radius=point.radius,
        speed_step=0,
        height_step=0,
        heading_step=0,
        event=0.5,
        duration=duration,
        gust_duration=0,
        elevator_pulse=pulse,
        effort=effort,
        trials=trials,
        **(advanced.settings() if advanced and mode != "open" else {"mode": mode}),
    )
    ctrl = pid if mode in ("pid","scheduled_pid") else None
    if advanced and mode != "open":
        ctrl = advanced
    elif mode == "scheduled":
        ctrl = restore_feedback(a, point, data.get("nodes"))
    result = simulate_at(a, s, point, ctrl, sensors=sensors)
    result["point_test"] = True
    return result
