"""Aerosonde 6-DOF Euler plant. SI units with body x forward, y right, z down."""

from dataclasses import dataclass, fields
from math import atan2, cos, hypot, isfinite, sin, sqrt

import numpy as np

STATES = ["pn", "pe", "pd", "phi", "theta", "psi", "u", "v", "w", "p", "q", "r"]
INPUTS = ["throttle", "elevator", "aileron", "rudder"]
WIND = ["wind_N", "wind_E", "wind_D", "gust_p", "gust_q", "gust_r"]
OUTPUTS = [
    "height",
    "phi",
    "theta",
    "psi",
    "u",
    "v",
    "w",
    "p",
    "q",
    "r",
    "Va",
    "alpha",
    "beta",
]
CALM = (0.0,) * 6


@dataclass(frozen=True)
class Aircraft:
    mass: float = 13.5
    gravity: float = 9.81
    rho: float = 1.2682
    Jx: float = 0.8244
    Jy: float = 1.135
    Jz: float = 1.759
    Jxz: float = 0.0
    S_wing: float = 0.55
    b: float = 2.90
    c: float = 0.19
    S_prop: float = 0.2027
    C_prop: float = 1.0
    k_motor: float = 50.0
    thrust_scale: float = 0.5
    surface_deg: float = 45.0
    C_L_0: float = 0.28
    C_D_0: float = 0.03
    C_m_0: float = -0.02338
    C_L_alpha: float = 3.45
    C_D_alpha: float = 0.3
    C_m_alpha: float = -0.38
    C_L_q: float = 0.0
    C_D_q: float = 0.0
    C_m_q: float = -3.6
    C_L_delta_e: float = -0.36
    C_D_delta_e: float = 0.0
    C_m_delta_e: float = -0.5
    C_Y_0: float = 0.0
    C_l_0: float = 0.0
    C_n_0: float = 0.0
    C_Y_beta: float = -0.98
    C_l_beta: float = -0.12
    C_n_beta: float = 0.25
    C_Y_p: float = 0.0
    C_l_p: float = -0.26
    C_n_p: float = 0.022
    C_Y_r: float = 0.0
    C_l_r: float = 0.14
    C_n_r: float = -0.35
    C_Y_delta_a: float = 0.0
    C_l_delta_a: float = 0.08
    C_n_delta_a: float = 0.06
    C_Y_delta_r: float = -0.17
    C_l_delta_r: float = 0.105
    C_n_delta_r: float = -0.032

    def __post_init__(self):
        for f in fields(self):
            v = getattr(self, f.name)
            if not isfinite(v) or abs(v) > 1e4:
                raise ValueError(f"Invalid parameter {f.name}")
            if not f.name.startswith("C_") and f.name != "Jxz" and v <= 0:
                raise ValueError(f"{f.name} must be positive")
        if self.Jx * self.Jz - self.Jxz**2 <= 1e-8:
            raise ValueError("Inertia matrix must be positive definite")
        if self.C_prop <= 0 or self.surface_deg > 90:
            raise ValueError("Check propeller coefficient and surface travel")

    @property
    def prop(self):
        return self.thrust_scale * self.rho * self.S_prop * self.C_prop

    @property
    def bounds(self):
        d = np.deg2rad(self.surface_deg)
        return np.array([0.0, -d, -d, -d]), np.array([1.0, d, d, d])

    @property
    def gamma(self):
        x, y, z, j = self.Jx, self.Jy, self.Jz, self.Jxz
        d = x * z - j * j
        return (
            j * (x - y + z) / d,
            (z * (z - y) + j * j) / d,
            z / d,
            j / d,
            (z - x) / y,
            j / y,
            (x * (x - y) + j * j) / d,
            x / d,
        )


def rotation(phi, theta, psi):
    """Body to NED direction cosine matrix."""
    a, b, c, d, e, f = cos(phi), sin(phi), cos(theta), sin(theta), cos(psi), sin(psi)
    return np.array(
        [
            [c * e, b * d * e - a * f, a * d * e + b * f],
            [c * f, b * d * f + a * e, a * d * f - b * e],
            [-d, b * c, a * c],
        ]
    )


def air(x, wind=CALM, R=None):
    if R is None:
        R = rotation(*x[3:6])
    u, v, w = x[6:9] - R.T @ wind[:3]
    va = sqrt(u * u + v * v + w * w)
    if va < 1e-5:
        raise ValueError("Airspeed is too small for the aerodynamic model")
    return va, atan2(w, u), atan2(v, hypot(u, w))


def output(x, wind=CALM):
    return np.array([-x[2], *x[3:], *air(x, wind)])


def loads(a, x, cmd, wind=CALM, R=None):
    """Net body forces and moments including gravity and thrust."""
    va, alpha, beta = air(x, wind, R)
    p, q, r = x[9:12] + np.asarray(wind[3:6])
    t, de, da, dr = cmd
    ph, th = x[3:5]
    P, Q, Rr = p * a.b / (2 * va), q * a.c / (2 * va), r * a.b / (2 * va)
    qs = 0.5 * a.rho * va**2 * a.S_wing
    L = qs * (a.C_L_0 + a.C_L_alpha * alpha + a.C_L_q * Q + a.C_L_delta_e * de)
    D = qs * (a.C_D_0 + a.C_D_alpha * alpha + a.C_D_q * Q + a.C_D_delta_e * de)
    Y = qs * (
        a.C_Y_0
        + a.C_Y_beta * beta
        + a.C_Y_p * P
        + a.C_Y_r * Rr
        + a.C_Y_delta_a * da
        + a.C_Y_delta_r * dr
    )
    roll = (
        qs
        * a.b
        * (
            a.C_l_0
            + a.C_l_beta * beta
            + a.C_l_p * P
            + a.C_l_r * Rr
            + a.C_l_delta_a * da
            + a.C_l_delta_r * dr
        )
    )
    pitch = (
        qs * a.c * (a.C_m_0 + a.C_m_alpha * alpha + a.C_m_q * Q + a.C_m_delta_e * de)
    )
    yaw = (
        qs
        * a.b
        * (
            a.C_n_0
            + a.C_n_beta * beta
            + a.C_n_p * P
            + a.C_n_r * Rr
            + a.C_n_delta_a * da
            + a.C_n_delta_r * dr
        )
    )
    weight = a.mass * a.gravity
    thrust = a.prop * ((a.k_motor * t) ** 2 - va**2)
    return np.array(
        [
            thrust - D * cos(alpha) + L * sin(alpha) - weight * sin(th),
            Y + weight * cos(th) * sin(ph),
            -D * sin(alpha) - L * cos(alpha) + weight * cos(th) * cos(ph),
            roll,
            pitch,
            yaw,
        ]
    )


def rhs(a, x, cmd, wind=CALM):
    ph, th, ps, u, v, w, p, q, r = x[3:]
    if abs(th) >= 1.56:
        raise ValueError("Euler pitch singularity approached")
    R = rotation(ph, th, ps)
    X, Y, Z, l, m, n = loads(a, x, cmd, wind, R)
    g1, g2, g3, g4, g5, g6, g7, g8 = a.gamma
    yaw_rate = (q * sin(ph) + r * cos(ph)) / cos(th)
    return np.array(
        [
            *(R @ x[6:9]),
            p + yaw_rate * sin(th),
            q * cos(ph) - r * sin(ph),
            yaw_rate,
            X / a.mass + r * v - q * w,
            Y / a.mass + p * w - r * u,
            Z / a.mass + q * u - p * v,
            g1 * p * q - g2 * q * r + g3 * l + g4 * n,
            g5 * p * r - g6 * (p * p - r * r) + m / a.Jy,
            g7 * p * q - g1 * q * r + g4 * l + g8 * n,
        ]
    )


def step(a, x, cmd, wind=CALM, dt=0.01, *, allow_contact=False):
    """RK4 with commands and wind held for one controller tick."""
    k1 = rhs(a, x, cmd, wind)
    k2 = rhs(a, x + dt * k1 / 2, cmd, wind)
    k3 = rhs(a, x + dt * k2 / 2, cmd, wind)
    k4 = rhs(a, x + dt * k3, cmd, wind)
    y = x + dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6
    if not np.isfinite(y).all() or np.linalg.norm(y[6:9]) > 120 or (not allow_contact and y[2] >= 0):
        raise ValueError("Run left the simulation envelope or reached ground level")
    return y
