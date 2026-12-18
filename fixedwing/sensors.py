"""Body-aligned measurement models. SI, except magnetic field in microtesla."""

from dataclasses import asdict, dataclass

import numpy as np

from .model import loads, rotation

G0 = 9.80665
IMU_HZ = 100
DT = 1.0 / IMU_HZ
MAG_HZ = 50
GPS_SIGMA = np.array([0.10, 0.10, 0.15])
MAG_SIGMA = np.array([0.20, 0.20, 0.30])


@dataclass(frozen=True)
class SensorConfig:
    feedback: str = "ekf"
    seed: int = 42
    gps_hz: int = 5
    noise: float = 1.0
    gyro_x: float = 0.03
    gyro_y: float = -0.02
    gyro_z: float = 0.05
    accel_bias_mg: float = 1.0
    mag_x: float = 0.0
    mag_y: float = 0.0
    mag_z: float = 0.0
    declination: float = -3.0
    inclination: float = 63.0
    field_ut: float = 48.0

    def __post_init__(self):
        if self.feedback not in ("ideal", "ekf", "complementary"):
            raise ValueError("Unknown attitude feedback mode")
        for key, value in asdict(self).items():
            if key != "feedback" and (
                isinstance(value, bool) or not np.isfinite(value)
            ):
                raise ValueError(f"Check {key}")
        if (
            self.gps_hz not in (1, 5)
            or not 0 <= self.seed <= 2**32 - 1
            or int(self.seed) != self.seed
        ):
            raise ValueError("Use 1 or 5 Hz GPS and an unsigned 32-bit integer seed")
        if not (
            0 <= self.noise <= 10
            and 0 <= self.accel_bias_mg <= 100
            and max(abs(self.gyro_x), abs(self.gyro_y), abs(self.gyro_z)) <= 10
            and max(abs(self.mag_x), abs(self.mag_y), abs(self.mag_z)) <= 100
        ):
            raise ValueError("Check sensor noise and residual bias limits")
        if not (
            10 <= self.field_ut <= 100
            and abs(self.inclination) <= 85
            and abs(self.declination) <= 180
        ):
            raise ValueError(
                "Check magnetic field strength, inclination and declination"
            )

    @property
    def field(self):
        inc, dec = np.deg2rad([self.inclination, self.declination])
        return self.field_ut * np.array(
            [np.cos(inc) * np.cos(dec), np.cos(inc) * np.sin(dec), np.sin(inc)]
        )


def digital(value, scale, limit):
    """Clip to configured full scale, then quantize to signed 16-bit counts."""
    return (
        np.clip(np.rint(np.clip(value, -limit, limit) * scale), -32768, 32767) / scale
    )


class MPU6050:
    """±4 g / ±500 deg/s, effective noise bandwidth 42 Hz."""

    def __init__(self, cfg, rng):
        self.rng = rng
        self.gyro_bias = np.deg2rad([cfg.gyro_x, cfg.gyro_y, cfg.gyro_z])
        self.acc_bias = rng.normal(size=3) * cfg.accel_bias_mg * 1e-3 * G0
        self.sigma = (
            cfg.noise
            * np.sqrt(42)
            * np.array([400e-6 * G0] * 3 + [np.deg2rad(0.005)] * 3)
        )

    def sample(self, specific_force, rates):
        noise = self.rng.normal(size=6) * self.sigma
        acc = digital(specific_force + self.acc_bias + noise[:3], 8192 / G0, 4 * G0)
        gyro = digital(
            rates + self.gyro_bias + noise[3:], 65.5 * 180 / np.pi, np.deg2rad(500)
        )
        return acc, gyro


class QMC5883P:
    """±2 gauss. Residual hard-iron errors are specified in body axes."""

    def __init__(self, cfg, rng):
        self.rng = rng
        self.field = cfg.field
        self.bias = np.array([cfg.mag_x, cfg.mag_y, cfg.mag_z])
        self.sigma = cfg.noise * MAG_SIGMA

    def sample(self, R):
        return digital(
            R.T @ self.field + self.bias + self.sigma * self.rng.normal(size=3),
            150.0,
            200.0,
        )


class NEO6M:
    """GPS6MV2 with an established fix. Local NED metres and m/s."""

    def __init__(self, cfg, rng):
        self.rng = rng
        self.position_sigma = (
            np.array([2.5 / np.sqrt(2 * np.log(2))] * 2 + [4.0]) * cfg.noise
        )
        self.velocity_sigma = GPS_SIGMA * cfg.noise
        self.persistence = np.exp(-1 / (cfg.gps_hz * 10))
        self.offset = self.rng.normal(size=3)

    def sample(self, pos, vel):
        c = self.persistence
        self.offset = c * self.offset + np.sqrt(1 - c * c) * self.rng.normal(size=3)
        return (
            np.round(pos + self.position_sigma * self.offset, 2),
            np.round(vel + self.velocity_sigma * self.rng.normal(size=3), 2),
        )


@dataclass(frozen=True)
class Measurements:
    accel: np.ndarray
    gyro: np.ndarray
    mag: np.ndarray
    gps_pos: np.ndarray
    gps_vel: np.ndarray
    new_mag: bool
    new_gps: bool


class SensorSuite:
    def __init__(self, cfg):
        streams = np.random.SeedSequence(int(cfg.seed)).spawn(3)
        self.imu = MPU6050(cfg, np.random.default_rng(streams[0]))
        self.mag = QMC5883P(cfg, np.random.default_rng(streams[1]))
        self.gps = NEO6M(cfg, np.random.default_rng(streams[2]))
        self.gps_period = IMU_HZ // int(cfg.gps_hz)
        self.counts = {"imu": 0, "mag": 0, "gps": 0}

    def sample(self, tick, a, x, held_command, wind, *, ground_accel=None):
        R = rotation(*x[3:6])
        # Body acceleration sensed at the CG excludes gravity. The input is
        # the previous tick's command to avoid a measurement/control algebraic loop.
        if ground_accel is None:
            specific = loads(a, x, held_command, wind, R)[:3] / a.mass - a.gravity * R[2]
        else:
            # The runway constraint supplies the missing normal force.
            specific = R.T @ np.array([ground_accel, 0, -a.gravity])
        accel, gyro = self.imu.sample(specific, x[9:])
        new_mag = tick % (IMU_HZ // MAG_HZ) == 0
        new_gps = tick % self.gps_period == 0
        self.counts["imu"] += 1
        if new_mag:
            self.magnetic = self.mag.sample(R)
            self.counts["mag"] += 1
        if new_gps:
            self.pos, self.vel = self.gps.sample(x[:3], R @ x[6:9])
            self.counts["gps"] += 1
        return Measurements(
            accel, gyro, self.magnetic, self.pos, self.vel, new_mag, new_gps
        )
