"""Bounded Optuna trim study with exact kinematic and control elimination."""

from dataclasses import dataclass
from functools import lru_cache
from math import asin, atan, cos, pi, sin, sqrt

import numpy as np
import optuna

from .model import air, rhs

optuna.logging.set_verbosity(optuna.logging.WARNING)


@dataclass(frozen=True)
class Trim:
    x: np.ndarray
    cmd: np.ndarray
    dx: np.ndarray
    history: tuple
    speed: float
    climb: float
    radius: float

    @property
    def residual(self):
        return float(np.linalg.norm(self.dx[6:]))


@lru_cache(maxsize=128)
def trim(a, speed=25.0, climb=0.0, radius=0.0, altitude=100.0, trials=24, seed=7):
    """Signed radius, positive right. Zero requests straight flight in still air."""
    if not (
        5 <= speed <= 60
        and abs(climb) < speed
        and altitude > 0
        and (radius == 0 or abs(radius) >= 1)
        and 12 <= trials <= 500
    ):
        raise ValueError("Check airspeed, climb, altitude, radius and trial budget")
    path = asin(climb / speed)
    omega = speed * cos(path) / radius if radius else 0.0
    bank = atan(speed * omega / a.gravity)
    lo, hi = a.bounds
    qs = 0.5 * a.rho * speed**2 * a.S_wing
    _g1, _g2, g3, g4, _g5, _g6, _g7, g8 = a.gamma
    moments = qs * np.array(
        [
            [0, a.b * a.C_l_delta_a, a.b * a.C_l_delta_r],
            [a.c * a.C_m_delta_e, 0, 0],
            [0, a.b * a.C_n_delta_a, a.b * a.C_n_delta_r],
        ]
    )
    effectiveness = np.array([[g3, 0, g4], [0, 1 / a.Jy, 0], [g4, 0, g8]]) @ moments
    if np.linalg.cond(effectiveness) > 1e10:
        raise ValueError("Insufficient independent control authority for trim")

    def candidate(z):
        alpha, phi = z
        theta = path + alpha
        if abs(theta) >= 1.54:
            raise ValueError("Pitch outside trim envelope")
        # A*cos(beta) + B*sin(beta) = climb / speed. Choose the small root.
        A = sin(theta) * cos(alpha) - cos(theta) * cos(phi) * sin(alpha)
        B = -sin(phi) * cos(theta)
        s = climb / speed
        disc = B * B + A * A - s * s
        if disc < -1e-12:
            raise ValueError("No compatible sideslip")
        beta = (
            0.0
            if abs(phi) < 1e-8
            else 2 * atan((s - A) / (B + np.copysign(sqrt(max(0.0, disc)), B)))
        )
        x = np.array(
            [
                0.0,
                0.0,
                -altitude,
                phi,
                theta,
                0.0,
                speed * cos(alpha) * cos(beta),
                speed * sin(beta),
                speed * sin(alpha) * cos(beta),
                -omega * sin(theta),
                omega * sin(phi) * cos(theta),
                omega * cos(phi) * cos(theta),
            ]
        )
        cmd = np.zeros(4)
        cmd[1:] = np.linalg.solve(effectiveness, -rhs(a, x, cmd)[9:])
        cmd[0] = sqrt(max(0.0, -rhs(a, x, cmd)[6] * a.mass / a.prop)) / a.k_motor
        cmd = np.clip(cmd, lo, hi)
        dx = rhs(a, x, cmd)
        violations = np.maximum(
            0.0,
            [
                abs(beta) - pi / 18,
                abs(x[7]) - 5.0,
                -10 - x[6],
                max(abs(x[9:])) - pi / 4,
                abs(theta) - pi / 4,
            ],
        )
        score = np.linalg.norm(dx[6:]) + 100 * np.linalg.norm(violations)
        return x, cmd, dx, float(score)

    study = optuna.create_study(
        direction="minimize",
        sampler=optuna.samplers.TPESampler(seed=seed, n_startup_trials=6),
    )
    estimate = (a.mass * a.gravity * cos(path) / (qs * cos(bank)) - a.C_L_0) / max(
        0.01, a.C_L_alpha
    )

    def queue(z):
        params = {"alpha": float(np.clip(z[0], -pi / 4, pi / 4))}
        if radius:
            params["phi"] = float(np.clip(z[1], -pi / 4, pi / 4))
        study.enqueue_trial(params)

    def coordinates(params):
        return np.array([params["alpha"], params.get("phi", 0.0)])

    def objective(trial):
        trial.suggest_float("alpha", -pi / 4, pi / 4)
        if radius:
            trial.suggest_float("phi", -pi / 4, pi / 4)
        try:
            return candidate(coordinates(trial.params))[3]
        except ValueError:
            return 1e9

    queue([estimate, bank])
    study.optimize(objective, n_trials=trials - 6)
    # Propose local force-balance corrections as additional bounded Optuna trials.
    # This avoids using a stochastic sample alone as an equilibrium certificate.
    for _ in range(6):
        best = study.best_trial
        if best.value < 1e-10 or best.value >= 1e9:
            break
        z = coordinates(best.params)

        def imbalance(point):
            dx = candidate(point)[2]
            return dx[[8, 7]] if radius else dx[[8]]

        try:
            h = 1e-5
            J = np.column_stack(
                [
                    (imbalance(z + h * d) - imbalance(z - h * d)) / (2 * h)
                    for d in np.eye(2)[: 2 if radius else 1]
                ]
            )
            delta = np.linalg.solve(J, imbalance(z))
            z[: len(delta)] -= delta
            queue(z)
        except (ValueError, np.linalg.LinAlgError):
            pass
        study.optimize(objective, n_trials=1)
    if study.best_value > 1e-6:
        raise ValueError(
            f"No feasible trim at {speed:g} m/s (score {study.best_value:.3g}). "
            "Check turn radius, mass, controls and airspeed."
        )
    x, cmd, dx, _ = candidate(coordinates(study.best_params))
    if (
        max(
            abs(dx[2] + climb),
            abs(dx[3]),
            abs(dx[4]),
            abs(dx[5] - omega),
            abs(air(x)[0] - speed),
        )
        > 1e-7
    ):
        raise ValueError("Trim kinematics failed validation")
    for v in (x, cmd, dx):
        v.setflags(write=False)
    return Trim(x, cmd, dx, tuple(t.value for t in study.trials), speed, climb, radius)
