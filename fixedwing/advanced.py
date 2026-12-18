"""Sampled LQG and full-state H-infinity wind attenuation at scheduled trims."""

import numpy as np
from scipy.linalg import block_diag, expm, solve_continuous_are, solve_discrete_are

from .design import Feedback, Node, Schedule, atan_wrap, cost_matrices, linearize
from .model import air
from .sensors import DT


def sampled(A, B):
    """Exact zero-order hold for the frozen plant, including the wind inputs."""
    n, m = B.shape
    continuous = np.zeros((n + m, n + m))
    continuous[:n, :] = np.hstack((A, B))
    discrete = expm(continuous * DT)
    return discrete[:n, :n], discrete[:n, n:]


def _radius(matrix):
    return float(np.max(np.abs(np.linalg.eigvals(matrix))))


def lqg(Ad, Bd, Q, R, noise_scale):
    """Discrete regulator and current-estimate Kalman filter, with H = I."""
    P = solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    # Per-tick standard deviations for down, attitude, body velocity and rates.
    process = np.array([0.015, *([0.0015] * 3), *([0.04] * 3), *([0.008] * 3)])
    sensor = np.array([0.15, *([0.01] * 3), *([0.1] * 3), *([0.025] * 3)])
    W = np.diag(process**2)
    V = np.diag((sensor * noise_scale) ** 2)
    I = np.eye(len(Ad))
    prior = solve_discrete_are(Ad.T, I, W, V)
    correction = np.linalg.solve(prior + V, prior).T
    radius = _radius((I - correction) @ Ad)
    if radius >= 1:
        raise ValueError("Unstable LQG observer at the selected point")
    return K, correction, radius


def hinf(A, B, E, Q, R, margin):
    """Search the stabilizing full-information Riccati branch with Dzw = 0."""
    G = B @ np.linalg.solve(R, B.T)
    combined = np.hstack((B, E))

    def solve(gamma):
        penalty = block_diag(R, -(gamma**2) * np.eye(E.shape[1]))
        try:
            P = solve_continuous_are(A, combined, Q, penalty)
        except np.linalg.LinAlgError:
            return None
        game = G - E @ E.T / gamma**2
        residual = A.T @ P + P @ A + Q - P @ game @ P
        relative = np.linalg.norm(residual) / (
            np.linalg.norm(Q) + 2 * np.linalg.norm(P @ A)
        )
        if (
            relative > 1e-7
            or np.linalg.eigvalsh(P).min() <= 0
            or np.linalg.eigvals(A - game @ P).real.max() >= -1e-8
        ):
            return None
        return np.linalg.solve(R, B.T @ P), float(relative)

    lo, hi = 0.0, 1.0
    while solve(hi) is None:
        lo, hi = hi, hi * 2
        if hi > 1e5:
            raise ValueError("No feasible H-infinity wind gain at this trim")
    for _ in range(16):
        mid = (lo + hi) / 2
        if solve(mid) is None:
            lo = mid
        else:
            hi = mid
    gamma = hi * margin
    answer = solve(gamma)
    if answer is None:
        raise ValueError("Increase the H-infinity design margin")
    K, residual = answer
    return K, gamma, residual


def sampled_peak(closed, E, K, Q, R):
    """Frequency sweep for the frozen weighted wind-to-performance map."""
    omega = np.r_[0.0, np.logspace(-3, 3, 301)]
    pencil = 1j * omega[:, None, None] * np.eye(len(closed)) - closed
    weighted = np.vstack((np.sqrt(Q), np.sqrt(R) @ K))
    response = weighted @ np.linalg.solve(pencil, E)
    return float(np.linalg.svd(response, compute_uv=False).max())


class Advanced(Schedule):
    """Scheduled regulator with per-node diagnostics and optional observer."""

    def __init__(self, a, initial, target, effort, trials, mode, scale, points=None):
        if mode not in ("lqg", "hinf"):
            raise ValueError("Unknown advanced controller")
        low, high = (0.1, 10) if mode == "lqg" else (1.05, 5)
        if type(scale) not in (int, float) or not low <= scale <= high:
            raise ValueError(f"Use a {mode} scale from {low} to {high}")
        self.mode = mode
        self.scale = scale
        self.air_relative = mode == "lqg"
        self.observers = {}
        self.diagnostics = []
        self.estimate = None
        if points is None:
            super().__init__(a, initial, target, effort, trials, designer=self._design)
        else:
            Feedback.__init__(self, a, [self._design(a, t, effort) for t in points])

    def _design(self, a, t, effort):
        model = linearize(a, t)
        A, inputs = model.A[2:, 2:], model.B[2:]
        B = inputs[:, :4]
        Ad, Bd = sampled(A, inputs)
        Q, R = cost_matrices(effort)
        if self.mode == "lqg":
            K, L, radius = lqg(Ad, Bd[:, :4], Q, R, self.scale)
            self.observers[t.speed] = (Ad, Bd, L)
            info = {"observer_radius": radius}
        else:
            K, gamma, residual = hinf(A, B, inputs[:, 4:7], Q, R, self.scale)
            peak = sampled_peak(A - B @ K, inputs[:, 4:7], K, Q, R)
            if peak >= gamma:
                raise ValueError(
                    f"Wind response exceeds requested bound at {t.speed:g} m/s"
                )
            info = {"gamma": gamma, "residual": residual, "peak": peak}
        poles = np.linalg.eigvals(A - B @ K)
        control_radius = _radius(Ad - Bd[:, :4] @ K)
        if poles.real.max() >= 0 or control_radius >= 1:
            raise ValueError(f"Unstable sampled regulator at {t.speed:g} m/s")
        self.diagnostics.append(
            {"speed": t.speed, "control_radius": control_radius, **info}
        )
        return Node(t, K, poles)

    def describe(self):
        return {"mode": self.mode, "scale": self.scale, "diagnostics": self.diagnostics}

    def settings(self):
        key = "lqg_noise" if self.mode == "lqg" else "hinf_margin"
        return {"mode": self.mode, key: self.scale}

    def observe(self, feedback, previous_cmd, previous_wind):
        """Correct the one-tick prediction with the selected feedback measurements."""
        if self.estimate is None:
            self.estimate = feedback[2:].copy()
            return feedback
        n, m, f = self.interpolate(air(feedback, previous_wind)[0])
        predicted = np.zeros(10)
        correction = np.zeros((10, 10))
        for node, weight in ((n, 1 - f), (m, f)):
            t = node.point
            Ad, Bd, L = self.observers[t.speed]
            delta = self.estimate - t.x[2:]
            du = np.concatenate((previous_cmd - t.cmd, previous_wind))
            predicted += weight * (t.x[2:] + DT * t.dx[2:] + Ad @ delta + Bd @ du)
            correction += weight * L
        innovation = feedback[2:] - predicted
        innovation[3] = atan_wrap(innovation[3])
        self.estimate = predicted + correction @ innovation
        return np.concatenate((feedback[:2], self.estimate))
