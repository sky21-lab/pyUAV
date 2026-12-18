"""Fit LQR weights or cascaded PID gains to step and pulse response limits."""

from dataclasses import asdict, dataclass, replace

import numpy as np
from scipy.linalg import expm
from scipy.optimize import differential_evolution

from .advanced import Advanced
from .design import Feedback, design, linearize, lqr_gain
from .model import CALM, INPUTS, air, step
from .pid import PID, PIDSchedule, PIDNode
from .trim import trim
from .sensors import DT

HORIZON = 12.0
PULSE = 0.5
# Q entries followed by the R entry for the disturbed actuator.
CHANNELS = {
    "altitude": ("pd", "theta", "q", "elevator"),
    "heading": ("psi", "phi", "p", "aileron"),
    "airspeed": ("u", "w", "theta", "throttle"),
}


@dataclass(frozen=True)
class Targets:
    channel: str = "altitude"
    rise: float = 1.5
    overshoot: float = 5.0
    settling: float = 3.0
    rejection: float = 0.1

    def __post_init__(self):
        if self.channel not in CHANNELS:
            raise ValueError("Choose altitude, heading or airspeed")
        if not (
            0.05 <= self.rise <= HORIZON
            and 0 <= self.overshoot <= 100
            and 0.05 <= self.settling <= HORIZON
            and 0.001 <= self.rejection <= 100
        ):
            raise ValueError(
                "Check rise and settling times, overshoot and disturbance limits"
            )


def measure(response, disturbance, amplitude, dt):
    """Signed step, peak overshoot and 2% settling with a final 0.5 s dwell."""
    y = np.asarray(response) / amplitude
    low, high = np.flatnonzero(y >= 0.1), np.flatnonzero(y >= 0.9)
    last = np.flatnonzero(np.abs(y - 1) > 0.02)
    settled = int(last[-1] + 1) if last.size else 0
    return {
        "rise": float((high[0] - low[0]) * dt) if high.size else None,
        "overshoot": max(0.0, float(100 * (y.max() - 1))),
        "settling": settled * dt if (len(y) - 1 - settled) * dt >= 0.5 else None,
        "rejection": float(np.max(np.abs(disturbance))),
    }


def _loss(metrics, targets):
    # Penalize missed limits, including a zero overshoot request. Break ties
    # among passing designs in favor of smaller normalized response values.
    loss = 0.0
    for name, value in metrics.items():
        limit = getattr(targets, name)
        scale = max(limit, 1.0) if name == "overshoot" else limit
        if value is None:
            loss += 1000
        else:
            loss += max(0, (value - limit) / scale) ** 2 + 0.002 * value / scale
    return loss


def _experiment(t, ctrl, channel):
    # Build matching small-signal references and nonlinear commands.
    delta = np.zeros(10)
    ff = np.zeros(4)
    output = np.zeros(10)
    pulse = np.zeros(4)
    actuator = CHANNELS[channel][-1]
    pulse[INPUTS.index(actuator)] = 0.05 if actuator == "throttle" else np.deg2rad(2)
    command = np.zeros(3)
    if channel == "altitude":
        amplitude = command[1] = 1.0
        delta[0] = output[0] = -1.0
    elif channel == "heading":
        amplitude = 5.0
        delta[3] = command[2] = np.deg2rad(amplitude)
        output[3] = 180 / np.pi
    else:
        grid = (12, 40) if isinstance(ctrl, PID) else ctrl.grid
        up, down = grid[-1] - t.speed, t.speed - grid[0]
        if max(up, down) < 1:
            raise ValueError("Airspeed tuning needs a schedule spanning a 1 m/s step")
        amplitude = command[0] = 1.0 if up >= 1 else -1.0
        if not isinstance(ctrl, PID):
            n, m, f = ctrl.interpolate(t.speed + amplitude)
            delta = (n.point.x + f * (m.point.x - n.point.x) - t.x)[2:]
            ff = n.point.cmd + f * (m.point.cmd - n.point.cmd) - t.cmd
        output[4:7] = t.x[6:9] / t.speed
    return amplitude, command, delta, ff, output, pulse


def _linear_response(A, B, K, experiment):
    amplitude, _, delta, ff, output, pulse = experiment
    dt = 0.025
    # Exact zero-order-hold update of two continuous closed-loop experiments.
    closed = A - B @ K
    transition = expm(closed * dt)
    initial = K @ delta + ff
    forcing = B @ np.column_stack((initial, pulse))
    increment = np.linalg.solve(closed, (transition - np.eye(len(A))) @ forcing)
    state = np.zeros_like(increment)
    samples = np.zeros((round(HORIZON / dt) + 1, 2))
    for i in range(1, len(samples)):
        if i == round(PULSE / dt) + 1:
            increment[:, 1] = 0
        state = transition @ state + increment
        samples[i] = output @ state
    return measure(*samples.T, amplitude, dt), initial


def _verify(a, t, ctrl, channel, experiment):
    """Run separate, ideal-feedback tests with the actual clipped 100 Hz plant."""
    amplitude, command, _, _, _, pulse = experiment
    samples = np.empty((2, round(HORIZON / DT) + 1))
    clipped = 0
    for trial in range(2):
        if isinstance(ctrl, Advanced):
            ctrl.estimate = None
        previous = t.cmd
        if isinstance(ctrl, PID):
            ctrl.reset()
        x = t.x.copy()
        for i in range(samples.shape[1]):
            time = i * DT
            ref = np.array([t.speed, -t.x[2] + t.climb * time, t.x[5] + t.dx[5] * time])
            if channel == "altitude":
                value = -x[2] - ref[1]
            elif channel == "heading":
                value = np.degrees(x[5] - ref[2])
            else:
                value = air(x)[0] - ref[0]
            samples[trial, i] = value
            if i == samples.shape[1] - 1:
                break
            feedback = (
                ctrl.observe(x, previous, CALM)
                if isinstance(ctrl, Advanced) and ctrl.mode == "lqg"
                else x
            )
            u, limited = ctrl.command(
                feedback, CALM, ref + command if trial == 0 else ref
            )
            if trial == 1 and time < PULSE:
                u = u + pulse
                limited |= bool(np.any((u < ctrl.lo) | (u > ctrl.hi)))
                u = np.clip(u, ctrl.lo, ctrl.hi)
            clipped += int(limited)
            previous = u
            x = step(a, x, u, CALM, DT)
    return {
        "metrics": measure(*samples, amplitude, DT),
        "clipped_ticks": clipped,
        "step": samples[0, ::5].tolist(),
        "pulse": samples[1, ::5].tolist(),
    }


def _pid_response(controller, plant, experiment):
    """Linearize one digital controller tick, including integrators and speed filter."""
    amplitude, command, _, _, output, pulse = experiment
    t = controller.point
    ref = np.array([t.speed, -t.x[2], t.x[5]])
    initial = controller.state.copy()
    n = 10 + len(initial)

    def update(z):
        x = t.x.copy()
        x[2:] += z[:10]
        controller.state[:] = initial + z[10:n]
        u, _ = controller.command(x, CALM, ref + z[-1] * command)
        return np.concatenate((u - t.cmd, controller.state - initial))

    base = update(np.zeros(n + 1))
    jac = np.column_stack([(update(h) - base) / 1e-6 for h in np.eye(n + 1) * 1e-6])
    closed = np.vstack((plant[:, 10:] @ jac[:4], jac[4:]))
    closed[:10, :10] += plant[:, :10]
    transition = closed[:, :n]
    if np.max(np.abs(np.linalg.eigvals(transition))) > 1 + 1e-8:
        raise ValueError("Unstable local PID candidate")
    forcing = np.zeros((n, 2))
    forcing[:, 0] = closed[:, -1]
    forcing[:10, 1] = plant[:, 10:] @ pulse
    state = np.zeros_like(forcing)
    samples = np.zeros((round(HORIZON / DT) + 1, 2))
    for i in range(1, len(samples)):
        if i == round(PULSE / DT) + 1:
            forcing[:, 1] = 0
        state = transition @ state + forcing
        samples[i] = output @ state[:10]
    return measure(*samples.T, amplitude, DT), jac[:4, -1]


def _tune_schedule(a,t,baseline,targets,effort,trials):
    """Fit each row at its own trim, then check the interpolating controller."""
    rows = []
    points = {}
    for row in baseline.gains.schedule:
        point = t if row.speed==t.speed else trim(a,row.speed,t.climb,t.radius,-t.x[2],trials)
        points[row.speed] = point
        local, _ = tune(a,point,PID(a,point,row.gains),targets,effort)
        rows.append(PIDNode(row.speed,local.gains))
    points[t.speed] = t
    proposed = PIDSchedule(tuple(rows))
    results = {}
    for speed,point in points.items():
        initial = PID(a,point,baseline.gains)
        experiment = _experiment(point,initial,targets.channel)
        before = _verify(a,point,initial,targets.channel,experiment)
        results[speed] = dict(before=before,after=before,amplitude=experiment[0])
    accepted = False
    if proposed != baseline.gains:
        try:
            candidates = {}
            for speed,point in points.items():
                ctrl = PID(a,point,proposed)
                experiment = _experiment(point,ctrl,targets.channel)
                candidates[speed] = _verify(a,point,ctrl,targets.channel,experiment)
            changes = {v:_loss(candidates[v]["metrics"],targets)-_loss(results[v]["before"]["metrics"],targets) for v in points}
            if changes[t.speed] <= 0 and sum(changes.values()) < 0:
                accepted = True
                for speed in points:
                    results[speed]["after"] = candidates[speed]
        except (ValueError,ArithmeticError,np.linalg.LinAlgError):
            # A combination of locally valid gains can still leave the envelope.
            pass
    chosen = PID(a,t,proposed) if accepted else baseline
    return chosen,dict(controller="scheduled_pid",targets=asdict(targets),speed=t.speed,
        sample_dt=5*DT,**results[t.speed],accepted=accepted,
        breakpoints=[dict(speed=v,before=results[v]["before"]["metrics"],after=results[v]["after"]["metrics"]) for v in baseline.grid])


def tune(a, t, baseline, targets, effort=1.0, *, trials=24):
    """Return a verified feedback table and the response comparison at t."""
    if isinstance(baseline, PID) and baseline.scheduled:
        return _tune_schedule(a,t,baseline,targets,effort,trials)
    experiment = _experiment(t, baseline, targets.channel)
    if isinstance(baseline, Advanced):
        # Compare against a fresh scheduled LQR at the same trims without
        # treating an observer covariance or a robustness margin as an LQR cost.
        lqr = Feedback(a, [design(a, n.point, effort) for n in baseline.nodes])
        return baseline, {
            "controller": baseline.mode,
            "targets": asdict(targets),
            "speed": t.speed,
            "amplitude": experiment[0],
            "sample_dt": 5 * DT,
            "before": _verify(a, t, lqr, targets.channel, experiment),
            "after": _verify(a, t, baseline, targets.channel, experiment),
        }
    system = linearize(a, t)
    A, B = system.A[2:, 2:], system.B[2:, :4]
    pid = isinstance(baseline, PID)
    if pid:
        # Sample the plant with the same held inputs used by the flight simulator.
        continuous = np.zeros((14, 14))
        continuous[:10] = np.hstack((A, B))
        plant = expm(continuous * DT)[:10]
        loops = [targets.channel]
        if targets.channel != "airspeed":
            loops.append("pitch" if targets.channel == "altitude" else "roll")
        names = [f"{key}.{term}" for key in loops for term in ("Kp", "Ki", "Kd")]
    else:
        names = CHANNELS[targets.channel]

    def weights(z):
        return dict(zip(names, (10.0**z).tolist()))

    def pid_controller(z):
        gains = baseline.gains
        for loop, factors in zip(loops, (10.0**z).reshape(-1, 3)):
            values = (np.array(getattr(gains, loop)) * factors).tolist()
            gains = replace(gains, **{loop: values})
        return PID(a, t, gains)

    def cost(z):
        try:
            if pid:
                metrics, initial = _pid_response(pid_controller(z), plant, experiment)
            else:
                K, _ = lqr_gain(A, B, effort, weights(z))
                metrics, initial = _linear_response(A, B, K, experiment)
            u = t.cmd + initial
            excess = u - np.clip(u, baseline.lo, baseline.hi)
            return _loss(metrics, targets) + 0.001 * (z @ z) + excess @ excess
        except (ValueError, ArithmeticError, np.linalg.LinAlgError):
            return 1e9

    fit = differential_evolution(
        cost,
        ([(-0.9, 0.9)] if pid else [(-1.5, 1.5)]) * len(names),
        seed=7,
        popsize=4,
        maxiter=9 if pid else 5,
        x0=np.zeros(len(names)),
        polish=False,
        tol=0,
    )
    before = _verify(a, t, baseline, targets.channel, experiment)
    chosen, after, scales = baseline, before, None
    # A linear optimum can miss the nonlinear target. Try the best candidate
    # and a less aggressive one, retaining the current gains if neither helps.
    for z in (fit.x, fit.x / 2):
        try:
            if pid:
                _pid_response(pid_controller(z), plant, experiment)
            candidate = (
                pid_controller(z)
                if pid
                else Feedback(
                    a, [design(a, n.point, effort, weights(z)) for n in baseline.nodes]
                )
            )
            trial = _verify(a, t, candidate, targets.channel, experiment)
        except (ValueError, ArithmeticError, np.linalg.LinAlgError):
            continue
        if _loss(trial["metrics"], targets) < _loss(after["metrics"], targets):
            chosen, after, scales = candidate, trial, weights(z)
    if pid:
        baseline.reset()
        chosen.reset()
    return chosen, {
        "controller": "pid" if pid else "lqr",
        "targets": asdict(targets),
        "speed": t.speed,
        "amplitude": experiment[0],
        "sample_dt": 5 * DT,
        "before": before,
        "after": after,
        "weights": scales,
    }
