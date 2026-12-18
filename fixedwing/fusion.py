"""Attitude and gyro-bias estimation using measurements only. Body to NED."""

from math import atan2, hypot

import numpy as np
from scipy.spatial.transform import Rotation

from .sensors import GPS_SIGMA, MAG_SIGMA

I3 = np.eye(3)


def skew(v):
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def wrap(x):
    return (x + np.pi) % (2 * np.pi) - np.pi


def initial_rotation(m, field):
    # For steady turns, f = omega x v_body - g_body. Iterate using GPS
    # velocity to compensate the initial tilt for centripetal acceleration.
    dec = atan2(field[1], field[0])
    velocity = np.array([np.linalg.norm(m.gps_vel), 0.0, 0.0])
    for _ in range(5):
        d = skew(m.gyro) @ velocity - m.accel
        if np.linalg.norm(d) < 1.0e-5:
            raise ValueError("Insufficient specific force to align IMU")
        phi = atan2(d[1], d[2])
        theta = atan2(-d[0], hypot(d[1], d[2]))
        flat = Rotation.from_euler("xyz", [phi, theta, 0.0]).apply(m.mag)
        if hypot(flat[0], flat[1]) < 1.0:
            raise ValueError("Insufficient horizontal magnetic field to align heading")
        yaw = dec - atan2(flat[1], flat[0])
        rot = Rotation.from_euler("xyz", [phi, theta, yaw])
        velocity = rot.inv().apply(m.gps_vel)
    return rot


class AttitudeFilter:
    def __init__(self, gravity, field):
        self.g = np.array([0.0, 0.0, gravity])
        self.field = field
        self.bias = np.zeros(3)
        self.rot = None
        self.rejected_mag = 0

    def update(self, m, dt):
        if self.rot is None:
            self.rot = initial_rotation(m, self.field)
            self.velocity = m.gps_vel.copy()
        else:
            omega = (self.previous_gyro + m.gyro) * 0.5 - self.bias
            self.rot = self.rot * Rotation.from_rotvec(omega * dt)
            valid_mag = abs(
                np.linalg.norm(m.mag) - np.linalg.norm(self.field)
            ) < 0.2 * np.linalg.norm(self.field)
            if m.new_mag and not valid_mag:
                self.rejected_mag += 1
            self.correct(m, dt, omega, m.new_mag and valid_mag)
        self.previous_gyro = m.gyro
        return self.rot.as_euler("xyz"), m.gyro - self.bias


class Complementary(AttitudeFilter):
    """Match integrated inertial acceleration to GPS velocity changes."""

    def __init__(self, gravity, field):
        super().__init__(gravity, field)
        self.integral = np.zeros(3)
        self.elapsed = 0.0

    def correct(self, m, dt, omega, mag):
        self.integral += self.rot.apply(m.accel) * dt
        self.elapsed += dt
        correction = np.zeros(3)
        if m.new_gps:
            # A maneuvering accelerometer cannot be treated as a vertical reference.
            predicted = self.integral / self.elapsed
            observed = (m.gps_vel - self.velocity) / self.elapsed - self.g
            tilt = skew(predicted) @ observed / max(observed @ observed, 1.0)
            tilt[2] = 0.0
            correction += np.clip(tilt, -0.35, 0.35) * (
                1 - np.exp(-0.65 * self.elapsed)
            )
            self.velocity = m.gps_vel.copy()
            self.integral.fill(0.0)
            self.elapsed = 0.0
        if mag:
            b = self.rot.apply(m.mag)
            heading_error = wrap(
                atan2(self.field[1], self.field[0]) - atan2(b[1], b[0])
            )
            correction[2] = np.clip(heading_error, -0.5, 0.5) * (
                1 - np.exp(-0.8 * 2 * dt)
            )
        self.bias -= 0.025 * self.rot.inv().apply(correction)
        self.rot = Rotation.from_rotvec(correction) * self.rot


class ErrorStateEKF(AttitudeFilter):
    """Right-multiplicative nine-error-state filter: angle, NED velocity, gyro bias."""

    def __init__(self, gravity, field):
        super().__init__(gravity, field)
        self.P = np.diag(
            np.r_[np.deg2rad([1.0, 1.0, 3.0]), GPS_SIGMA, np.deg2rad([0.1] * 3)] ** 2
        )
        self.process = np.diag(
            [np.deg2rad(0.05) ** 2] * 3 + [0.05**2] * 3 + [np.deg2rad(0.003) ** 2] * 3
        )

    def update_vector(self, innovation, H, sigma):
        V = np.diag(sigma**2)
        PH = self.P @ H.T
        K = np.linalg.solve(H @ PH + V, PH.T).T
        delta = K @ innovation
        self.rot = self.rot * Rotation.from_rotvec(delta[:3])
        self.velocity += delta[3:6]
        self.bias += delta[6:]
        J = np.eye(9) - K @ H
        P = J @ self.P @ J.T + K @ V @ K.T
        reset = np.eye(9)
        reset[:3, :3] -= 0.5 * skew(delta[:3])
        self.P = reset @ P @ reset.T

    def correct(self, m, dt, omega, mag):
        R = self.rot.as_matrix()
        self.velocity += (R @ m.accel + self.g) * dt
        F = np.eye(9)
        F[:3, :3] -= skew(omega) * dt
        F[:3, 6:] = -I3 * dt
        F[3:6, :3] = -R @ skew(m.accel) * dt
        self.P = F @ self.P @ F.T + self.process * dt
        if mag:
            predicted = R.T @ self.field
            H = np.zeros((3, 9))
            H[:, :3] = skew(predicted)
            self.update_vector(m.mag - predicted, H, MAG_SIGMA)
        if m.new_gps:
            H = np.zeros((3, 9))
            H[:, 3:6] = I3
            self.update_vector(m.gps_vel - self.velocity, H, GPS_SIGMA)
