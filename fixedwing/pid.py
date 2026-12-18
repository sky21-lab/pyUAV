"""Cascaded flight controller. Angles and angular rates use radians internally."""

from bisect import bisect_right
from dataclasses import dataclass, fields
from functools import cached_property
from math import cos, sin

import numpy as np

from .design import atan_wrap
from .model import air, rotation
from .sensors import DT


@dataclass(frozen=True)
class PIDGains:
    """Each tuple is proportional, integral and derivative gain, in that order."""

    airspeed: tuple = (0.13, 0.045, 0.004)
    altitude: tuple = (0.045, 0.003, 0.016)
    heading: tuple = (1.9, 0.012, 0.2)
    pitch: tuple = (3.5, 0.4, 0.62)
    roll: tuple = (1.4, 0.2, 0.13)

    def __post_init__(self):
        for field in fields(self):
            values = getattr(self, field.name)
            if (
                not isinstance(values, (list, tuple))
                or len(values) != 3
                or any(type(v) not in (int, float) or not 0 <= v <= 100 for v in values)
            ):
                raise ValueError(
                    f"Check {field.name} PID gains (three numbers from 0 to 100)"
                )
            object.__setattr__(self, field.name, tuple(values))


LOOPS = tuple(f.name for f in fields(PIDGains))
SCHEDULED_PID_MODES = ("scheduled_pid", "optimized_scheduled_pid")
PID_MODES = ("pid", "optimized_pid", *SCHEDULED_PID_MODES)


@dataclass(frozen=True)
class PIDNode:
    speed: float
    gains: PIDGains

    def __post_init__(self):
        if type(self.speed) not in (int, float) or not 12 <= self.speed <= 40:
            raise ValueError("PID breakpoints must be between 12 and 40 m/s")
        if not isinstance(self.gains, PIDGains):
            raise ValueError("Each breakpoint needs five sets of PID gains")


@dataclass(frozen=True)
class PIDSchedule:
    """Linear interpolation of all fifteen gains, clamped outside the table."""

    schedule: tuple[PIDNode, ...]

    def __post_init__(self):
        object.__setattr__(self, "schedule", tuple(self.schedule))
        if not 2 <= len(self.schedule) <= 8 or not all(isinstance(n,PIDNode) for n in self.schedule):
            raise ValueError("Supply 2 to 8 PID breakpoints")
        if any(b <= a for a,b in zip(self.grid,self.grid[1:])):
            raise ValueError("PID airspeeds must be strictly increasing")

    @classmethod
    def default(cls):
        # Starting values only. Surface effectiveness varies with dynamic
        # pressure, climb sensitivity with speed and turn rate inversely.
        nominal = PIDGains()
        nodes = []
        for v in (18, 25, 35):
            ratio = 25/v
            factors = (ratio,ratio,1/ratio,ratio**2,ratio**2)
            gains = PIDGains(**{
                key:tuple(round(k*factor,7) for k in getattr(nominal,key))
                for key,factor in zip(LOOPS,factors)
            })
            nodes.append(PIDNode(v,gains))
        return cls(tuple(nodes))

    @cached_property
    def grid(self):
        return tuple(n.speed for n in self.schedule)

    @cached_property
    def matrix(self):
        values = np.array([[getattr(n.gains,key) for key in LOOPS] for n in self.schedule],dtype=float)
        values.setflags(write=False)
        return values

    def coefficients(self,speed):
        if not np.isfinite(speed):
            raise ValueError("Expected finite scheduling airspeed")
        right = bisect_right(self.grid,speed)
        if right == 0 or right == len(self.grid):
            return self.matrix[0 if right == 0 else -1]
        left = right - 1
        f = (speed-self.grid[left])/(self.grid[right]-self.grid[left])
        return self.matrix[left] + f*(self.matrix[right]-self.matrix[left])

    def at(self,speed):
        return PIDGains(**dict(zip(LOOPS,self.coefficients(speed).tolist())))


def parse_pid(data):
    """Read either a fixed PID record or a complete scheduled PID record."""
    if not isinstance(data, dict):
        raise ValueError("Expected a PID configuration")
    if "schedule" not in data:
        return PIDGains(**data)
    if set(data)!={"schedule"} or not isinstance(data["schedule"],(tuple,list)):
        raise ValueError("Supply a PID schedule without fixed gains")
    nodes=[]
    for row in data["schedule"]:
        if (not isinstance(row,dict) or set(row)!={"speed","gains"}
                or not isinstance(row["gains"],dict) or set(row["gains"])!=set(LOOPS)):
            raise ValueError("Each PID row needs speed and all five gain triples")
        nodes.append(PIDNode(row["speed"],PIDGains(**row["gains"])))
    return PIDSchedule(tuple(nodes))


class PID:
    """Outer speed, altitude and heading loops with inner pitch and bank feedback."""

    def __init__(self, a, point, gains):
        self.point, self.gains = point, gains
        self.lo, self.hi = a.bounds
        self.motor = a.k_motor
        self.bank_limit, self.pitch_limit = np.deg2rad([40, 20])
        self.scheduled = isinstance(gains,PIDSchedule)
        if self.scheduled:
            self.grid = gains.grid
        else:
            self.coefficients = tuple(getattr(gains,key) for key in LOOPS)
        # Five bounded integral contributions and low-pass filtered airspeed.
        self.state = np.zeros(6)
        self.reset()

    def reset(self):
        self.state.fill(0)
        self.state[5] = self.point.speed
        if self.scheduled:
            self.coefficients = self.gains.coefficients(self.state[5])

    def _loop(self, i, error, rate, lo, hi):
        kp, ki, kd = self.coefficients[i]
        raw = kp * error + self.state[i] - kd * rate
        # Freeze integration when it would drive a saturated output farther out.
        if not ((raw >= hi and error > 0) or (raw <= lo and error < 0)):
            self.state[i] = min(hi, max(lo, self.state[i] + DT * ki * error))
        return min(hi, max(lo, raw))

    def command(self, x, wind, reference, *, ground_pitch=None, pitch_bias=0.):
        t = self.point
        speed, height, heading = reference
        phi, theta, psi = x[3:6]
        p, q, r = x[9:12]
        R = rotation(phi, theta, psi)
        va = air(x, wind, R)[0] if ground_pitch is None else np.linalg.norm(x[6:9])
        acceleration = (va - self.state[5]) / (0.08 + DT)
        self.state[5] += DT * acceleration
        if self.scheduled:
            # Keep accumulated integral outputs and derivative filter state.
            # Only future integration increments use the new Ki.
            self.coefficients = self.gains.coefficients(self.state[5])
        climb = -(R[2] @ x[6:9])
        yaw_rate = (q * sin(phi) + r * cos(phi)) / cos(theta)
        pitch_rate = q * cos(phi) - r * sin(phi)
        roll_rate = p + yaw_rate * sin(theta)
        throttle, elevator, aileron, rudder = t.cmd
        throttle += (speed - t.speed) / self.motor
        thrust = self._loop(0, speed - va, acceleration, -throttle, 1 - throttle)
        if ground_pitch is not None:
            # No altitude or heading integration while constrained to the runway.
            de = self._loop(3, ground_pitch-theta, pitch_rate,
                            elevator-self.hi[1], elevator-self.lo[1])
            cmd = np.array([throttle+thrust, elevator-de, 0., 0.])
            return np.clip(cmd,self.lo,self.hi), bool(np.any((cmd[:2]<=self.lo[:2])|(cmd[:2]>=self.hi[:2])))
        pitch = self._loop(
            1, height + x[2], climb - t.climb, -self.pitch_limit, self.pitch_limit
        )
        bank = self._loop(
            2,
            atan_wrap(heading - psi),
            yaw_rate - t.dx[5],
            -self.bank_limit,
            self.bank_limit,
        )
        # Negative elevator deflection raises the nose in the supplied plant.
        pitch_cmd = self._loop(
            3,
            t.x[4] + pitch + pitch_bias - theta,
            pitch_rate,
            elevator - self.hi[1],
            elevator - self.lo[1],
        )
        yaw_damping = 0.14 * (r - t.x[11])
        roll_cmd = self._loop(
            4,
            t.x[3] + bank - phi,
            roll_rate,
            self.lo[2] - aileron,
            self.hi[2] - aileron,
        )
        raw = np.array(
            [
                throttle + thrust,
                elevator - pitch_cmd,
                aileron + roll_cmd - yaw_damping,
                rudder + 0.35 * roll_cmd + yaw_damping,
            ]
        )
        cmd = np.clip(raw, self.lo, self.hi)
        return cmd, bool(np.any((raw <= self.lo) | (raw >= self.hi)))
