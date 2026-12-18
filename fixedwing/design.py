"""Named numerical and analytical linearizations, plus airspeed-scheduled LQR."""

from dataclasses import dataclass
from math import cos, sin, tan

import control as ct
import numpy as np

from .model import INPUTS, OUTPUTS, STATES, WIND, air, output, rhs
from .trim import Trim, trim


def linearize(a, t, epsilon=1e-5):
    """Continuous local model. Inputs are controls followed by six wind channels."""
    base = np.r_[t.x, t.cmd, np.zeros(6)]

    def f(z):
        return np.r_[rhs(a, z[:12], z[12:16], z[16:]), output(z[:12], z[16:])]

    h = epsilon * np.maximum(1.0, np.abs(base))
    J = np.column_stack(
        [(f(base + d) - f(base - d)) / (2 * s) for d, s in zip(np.diag(h), h)]
    )
    return ct.ss(
        J[:12, :12],
        J[:12, 12:],
        J[12:, :12],
        J[12:, 12:],
        states=STATES,
        inputs=INPUTS + WIND,
        outputs=OUTPUTS,
    )


def analytical(a, t):
    """Transcription of Linearization/LinearizeUtilities.m, including its conventions."""
    phi, th, _psi, u, v, w, p, q, r = t.x[3:]
    motor, de, da, dr = t.cmd
    V, al, be = air(t.x)
    g1, g2, g3, g4, _g5, _g6, g7, g8 = a.gamma
    S = a.rho * a.S_wing
    sm = S / a.mass
    b, c = a.b, a.c
    g = a.gravity
    ca, sa = cos(al), sin(al)
    vc, vb = V * ca, V * cos(be)
    D = a.C_D_0 + a.C_D_alpha * al
    L = a.C_L_0 + a.C_L_alpha * al

    def body(d, l):
        return -d * ca + l * sa, -d * sa - l * ca

    xa, za = body(D, L)
    xq, zq = body(a.C_D_q, a.C_L_q)
    xe, ze = body(a.C_D_delta_e, a.C_L_delta_e)
    prop = a.rho * a.S_prop * a.C_prop / a.mass
    fx = sm * (-D + xa * al + xe * de + 0.25 * c * xq * q / V) - prop
    fz = sm * (-L + za * al + ze * de + 0.25 * c * zq * q / V)
    fm = (
        S
        * c
        / a.Jy
        * (a.C_m_0 + a.C_m_alpha * al + a.C_m_delta_e * de + 0.25 * c * a.C_m_q * q / V)
    )
    # MATLAB lines 136 and 140 omit chord on the additive C_m_alpha terms.
    A = [
        [
            u * fx - 0.5 * sm * w * xa,
            (-q + w * fx + 0.5 * sm * u * xa) * vc,
            -w + 0.25 * sm * V * c * xq,
            -g * cos(th),
            0,
        ],
        [
            (q + u * fz - 0.5 * sm * w * za) / vc,
            w * fz + 0.5 * sm * u * za,
            (u + 0.25 * sm * V * c * zq) / vc,
            -g * sin(th) / vc,
            0,
        ],
        [
            u * fm + 0.5 * S * w * a.C_m_alpha / a.Jy,
            (w * fm + 0.5 * S * u * a.C_m_alpha / a.Jy) * vc,
            0.25 * V * S * c * c * a.C_m_q / a.Jy,
            0,
            0,
        ],
        [0, 0, 1, 0, 0],
        [sin(th), -vc * ca, 0, u * cos(th) + w * sin(th), 0],
    ]
    # Source Z_delta_e uses the q coefficient and chord, not the elevator coefficient.
    B = [
        [0.5 * sm * V**2 * xe, prop * a.k_motor**2 * motor],
        [0.5 * sm * V**2 * zq * c / vc, 0],
        [0.5 * V**2 * S * c * a.C_m_delta_e / a.Jy, 0],
        [0, 0],
        [0, 0],
    ]

    def named(A, B, names, channels):
        return ct.ss(
            A,
            B,
            np.eye(5),
            np.zeros((5, 2)),
            states=names,
            outputs=names,
            inputs=channels,
        )

    lng = named(A, B, ["u", "alpha", "q", "theta", "height"], ["elevator", "throttle"])

    def coeff(axis):
        return np.array(
            [
                getattr(a, f"C_{axis}_{suffix}")
                for suffix in ("0", "beta", "p", "r", "delta_a", "delta_r")
            ]
        )

    ell, n = coeff("l"), coeff("n")

    def lateral(k, scale, dp, drate):
        k0, kb, kp, kr, ka, kd = k
        fv = v * (
            0.25 * b / V * (kp * p + kr * r) + k0 + kb * be + ka * da + kd * dr
        ) + 0.5 * kb * np.hypot(u, w)
        return np.array(
            [
                scale * fv,
                dp + 0.25 * scale * V * b * kp,
                drate + 0.25 * scale * V * b * kr,
                0.5 * scale * V**2 * ka,
                0.5 * scale * V**2 * kd,
            ]
        )

    Y = lateral(coeff("Y"), sm, w, -u)
    P = lateral(g3 * ell + g4 * n, S * b, g1 * q, -g2 * q)
    N = lateral(g4 * ell + g8 * n, S * b, g7 * q, -g1 * q)
    A = [
        [Y[0], Y[1] / vb, Y[2] / vb, g * cos(th) * cos(phi) / vb, 0],
        [P[0] * vb, P[1], P[2], 0, 0],
        [N[0] * vb, N[1], N[2], 0, 0],
        [0, 1, cos(phi) * tan(th), (q * cos(phi) - r * sin(phi)) * tan(th), 0],
        [0, 1, cos(phi) / cos(th), (p * cos(phi) - r * sin(phi)) / cos(th), 0],
    ]
    B = [Y[3:] / vb, P[3:], N[3:], [0, 0], [0, 0]]
    lat = named(A, B, ["beta", "p", "r", "phi", "psi"], ["aileron", "rudder"])
    return lng, lat


@dataclass
class Node:
    point: Trim
    gain: np.ndarray
    poles: np.ndarray


def cost_matrices(effort, weights=None):
    """Scale selected diagonal costs by state or actuator name."""
    weights = weights or {}
    q = [0.035, 3.0, 5.0, 2.0, 0.18, 0.4, 0.15, 0.15, 0.22, 0.15]
    r = [10.0, 14.0, 8.0, 12.0]
    Q = np.diag([v * weights.get(k, 1) for k, v in zip(STATES[2:], q)])
    R = np.diag([v * weights.get(k, 1) for k, v in zip(INPUTS, r)]) * effort
    return Q, R


def lqr_gain(A, B, effort, weights=None):
    Q, R = cost_matrices(effort, weights)
    K, _, poles = ct.lqr(A, B, Q, R, method="scipy")
    if np.max(poles.real) >= 0:
        raise ValueError("Unstable LQR design at a schedule node")
    return K, poles


def design(a, t, effort=1.0, weights=None):
    # North/east are cyclic position states. Keep down, attitude and body states.
    sys = linearize(a, t)
    A, B = sys.A[2:, 2:], sys.B[2:, :4]  # pyright: ignore[reportAttributeAccessIssue, reportCallIssue, reportArgumentType]
    return Node(t, *lqr_gain(A, B, effort, weights))


class Feedback:
    """Apply a table of previously designed gains without solving for new ones."""

    air_relative = True

    def __init__(self, a, nodes):
        self.a = a
        self.nodes = nodes
        if len(self.nodes) < 2:
            raise ValueError("Fewer than two feasible schedule nodes")
        self.grid = [n.point.speed for n in self.nodes]
        self.lo, self.hi = a.bounds

    def interpolate(self, v):
        i = min(max(1, int(np.searchsorted(self.grid, v))), len(self.grid) - 1)
        n, m = self.nodes[i - 1 : i + 1]
        f = min(
            1.0, max(0.0, (v - self.grid[i - 1]) / (self.grid[i] - self.grid[i - 1]))
        )
        return n, m, f

    def gain(self, v):
        n, m, f = self.interpolate(v)
        return n.gain + f * (m.gain - n.gain)

    def command(self, x, wind, reference):
        speed, height, heading = reference
        n, m, f = self.interpolate(speed)
        ref = n.point.x + f * (m.point.x - n.point.x)
        ref[2], ref[5] = -height, heading
        err = x[2:] - ref[2:]
        err[3] = atan_wrap(err[3])
        va, alpha, beta = air(x, wind)
        if self.air_relative:
            err[4:7] = (
                va
                * np.array([cos(alpha) * cos(beta), sin(beta), sin(alpha) * cos(beta)])
                - ref[6:9]
            )
        ff = n.point.cmd + f * (m.point.cmd - n.point.cmd)
        raw = ff - self.gain(va) @ err
        return np.clip(raw, self.lo, self.hi), bool(
            np.any((raw < self.lo) | (raw > self.hi))
        )


class Schedule(Feedback):
    """Design trim and LQR gains at the target, midpoint and neighboring speeds."""

    def __init__(self, a, initial, target, effort=1.0, trials=24, *, designer=design):
        grid = {
            initial.speed,
            target,
            max(12.0, min(initial.speed, target) - 2.0),
            min(40.0, max(initial.speed, target) + 2.0),
            (initial.speed + target) / 2,
        }
        # A steep turn may only be feasible near the requested airspeed.
        nodes = []
        for v in sorted(grid):
            try:
                t = (
                    initial
                    if v == initial.speed
                    else trim(
                        a, v, initial.climb, initial.radius, -initial.x[2], trials
                    )
                )
            except ValueError:
                if v in (target, initial.speed):
                    raise
                continue
            nodes.append(designer(a, t, effort))
        super().__init__(a, nodes)


def atan_wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi
