"""Errors of an IMU and of the navigation solution integrated from it.

The closed forms describe a body at rest whose errors are not corrected. They hold to
first order in the tilt error, which turns gravity into a horizontal acceleration. The
Allan variance separates white noise from the random walk of a bias in a recording taken
at rest (El-Sheimy, Hou & Niu, IEEE Trans. Instrum. Meas. 57(1), 2008). C++ mirror:
slam/inertial/imu_model.hpp.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from ..core.rng import Rng
from ..core.strapdown import ImuBias, ImuNoise, NavState, advance, unbiased_mean
from ..core.types import ImuSample, Vec3


def dead_reckon(
    samples: Sequence[ImuSample], start: NavState, bias: ImuBias, gravity: Vec3
) -> list[NavState]:
    """The state at the stamp of every sample, integrated from the first one."""
    states = [start]
    for a, b in zip(samples, samples[1:], strict=False):
        rate, force = unbiased_mean(a, b, bias)
        states.append(advance(states[-1], rate, force, gravity, b.stamp - a.stamp))
    return states


@dataclass(frozen=True)
class Drift:
    """Position error along one horizontal axis after some time at rest. The first two are
    errors caused by a constant bias, the others standard deviations."""

    accel_bias: float
    gyro_bias: float
    accel_noise: float
    gyro_noise: float
    accel_walk: float
    gyro_walk: float


def drift(t: float, accel_bias: float, gyro_bias: float, noise: ImuNoise, gravity: float) -> Drift:
    t2 = t * t
    root = math.sqrt(t)
    return Drift(
        0.5 * accel_bias * t2,
        gravity * gyro_bias * t2 * t / 6.0,
        noise.accel * t * root / math.sqrt(3.0),
        gravity * noise.gyro * t2 * root / math.sqrt(20.0),
        noise.accel_walk * t2 * root / math.sqrt(20.0),
        gravity * noise.gyro_walk * t2 * t * root / math.sqrt(252.0),
    )


def gyro_bias_drift(t: float, bias: float, gravity: float) -> float:
    """The exact horizontal error for a gyroscope bias about a horizontal axis. The tilt
    bias t turns the reaction to gravity by the same angle."""
    return gravity * (bias * t - math.sin(bias * t)) / (bias * bias)


def record_at_rest(count: int, dt: float, density: float, walk: float, rng: Rng) -> list[float]:
    """One axis of a sensor at rest: white noise on a bias that starts at zero."""
    sigma, step = density / math.sqrt(dt), walk * math.sqrt(dt)
    bias = 0.0
    out: list[float] = []
    for _ in range(count):
        out.append(bias + rng.gaussian(0.0, sigma))
        bias += rng.gaussian(0.0, step)
    return out


def cluster_sizes(count: int, per_decade: int) -> list[int]:
    """Numbers of samples per cluster, evenly spaced on a logarithmic axis, up to a ninth
    of the recording: longer clusters are too few for a usable variance."""
    out: list[int] = []
    k = 0
    while True:
        size = math.floor(math.pow(10.0, float(k) / float(per_decade)) + 0.5)
        if 9 * size > count:
            return out
        if not out or size > out[-1]:
            out.append(size)
        k += 1


def allan_deviation(readings: Sequence[float], dt: float, sizes: Sequence[int]) -> list[float]:
    """Square root of the overlapping Allan variance for clusters of m samples: half the
    mean squared difference of the averages of two successive clusters."""
    total = [0.0]
    for x in readings:
        total.append(total[-1] + x * dt)
    out: list[float] = []
    for m in sizes:
        terms = len(total) - 2 * m
        s = 0.0
        for k in range(terms):
            d = total[k + 2 * m] - 2.0 * total[k + m] + total[k]
            s += d * d
        tau = m * dt
        out.append(math.sqrt(s / (2.0 * tau * tau * terms)))
    return out


def allan_model(tau: float, density: float, walk: float) -> float:
    """Allan deviation of white noise plus a random walk."""
    return math.sqrt(density * density / tau + walk * walk * tau / 3.0)


def fit_allan(taus: Sequence[float], deviations: Sequence[float]) -> tuple[float, float]:
    """(density, walk) by linear least squares on the relative error of the variance. The
    number of independent clusters falls as 1 / tau, and so does the weight."""
    aa = ab = bb = ay = by = 0.0
    for tau, deviation in zip(taus, deviations, strict=True):
        variance = deviation * deviation
        a, b = 1.0 / (tau * variance), tau / (3.0 * variance)
        w = 1.0 / tau
        aa += w * a * a
        ab += w * a * b
        bb += w * b * b
        ay += w * a
        by += w * b
    det = aa * bb - ab * ab
    white = (bb * ay - ab * by) / det
    walk = (aa * by - ab * ay) / det
    # Noise in the estimate can push a small coefficient below zero.
    return math.sqrt(max(white, 0.0)), math.sqrt(max(walk, 0.0))
