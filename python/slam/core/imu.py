"""Gyroscope and accelerometer on a spline trajectory (spec/data_formats.md, "IMU 모델").

Mirrors the C++ `core/imu.hpp`. The exact readings come from the closed-form derivatives of
the trajectory. The simulator adds the two error terms of the usual IMU model: white noise,
given as a density so that the sampling rate does not change its integral, and a bias that
performs a random walk.
"""

from __future__ import annotations

import math

from .rng import Rng, Stream, substream
from .se3 import rotate, transpose
from .trajectory import MotionState, Spline
from .types import ImuConfig, ImuSample, ImuTruth, Vec3


def specific_force(state: MotionState, gravity: float) -> Vec3:
    """What an ideal accelerometer reads: R^T (a - g) with g = (0, 0, -gravity)."""
    ax, ay, az = state.acceleration
    return rotate(transpose(state.pose.r), (ax, ay, az + gravity))


class ImuSimulator:
    """Yields the samples of each step. ``at`` must be called once per step in order,
    because every call advances the substream and the biases."""

    def __init__(self, config: ImuConfig, trajectory: Spline, seed: int) -> None:
        self._config = config
        self._trajectory = trajectory
        self._rng: Rng = substream(seed, Stream.IMU)
        self._gyro_bias = config.gyro_bias
        self._accel_bias = config.accel_bias
        self._next = 0  # index of the next sample
        root_dt = math.sqrt(trajectory.tick / float(config.per_tick))
        self._gyro_noise = config.sigma_gyro / root_dt
        self._accel_noise = config.sigma_accel / root_dt
        self._gyro_step = config.sigma_gyro_walk * root_dt
        self._accel_step = config.sigma_accel_walk * root_dt

    def at(self, t: int) -> tuple[tuple[ImuSample, ...], ImuTruth]:
        """The samples up to the stamp of step t, and the truth at that stamp."""
        samples: list[ImuSample] = []
        while True:
            sample, truth = self._measure()
            samples.append(sample)
            if self._next > t * self._config.per_tick:
                return tuple(samples), truth

    def _measure(self) -> tuple[ImuSample, ImuTruth]:
        # Dividing first makes the sample at a step fall on its stamp exactly.
        stamp = float(self._next) / float(self._config.per_tick) * self._trajectory.tick
        state = self._trajectory.state(stamp)
        truth = ImuTruth(state.velocity, self._gyro_bias, self._accel_bias)
        gyro = self._perturb(_add(state.angular_rate, self._gyro_bias), self._gyro_noise)
        force = specific_force(state, self._config.gravity)
        accel = self._perturb(_add(force, self._accel_bias), self._accel_noise)
        self._gyro_bias = self._perturb(self._gyro_bias, self._gyro_step)
        self._accel_bias = self._perturb(self._accel_bias, self._accel_step)
        self._next += 1
        return ImuSample(stamp, gyro, accel), truth

    def _perturb(self, v: Vec3, sigma: float) -> Vec3:
        x = v[0] + self._rng.gaussian(0.0, sigma)
        y = v[1] + self._rng.gaussian(0.0, sigma)
        return x, y, v[2] + self._rng.gaussian(0.0, sigma)


def _add(a: Vec3, b: Vec3) -> Vec3:
    return a[0] + b[0], a[1] + b[1], a[2] + b[2]
