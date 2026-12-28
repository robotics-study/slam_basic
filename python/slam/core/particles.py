"""Operations on a weighted particle set that every particle filter of this repo shares.

All sums run over ascending particle index, so C++ and TypeScript reproduce every bit.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from .geometry import wrap
from .types import Pose


def effective_sample_size(weights: Sequence[float]) -> float:
    """N_eff = 1/Σw² of normalized weights: M if they are equal, 1 if one particle has all."""
    square = 0.0
    for w in weights:
        square += w * w
    return 1.0 / square


def systematic(weights: Sequence[float], uniform: float) -> list[int]:
    """Systematic (low-variance) resampling: the ancestor of every new particle.

    ``uniform`` in [0, 1) is the only random number. Particle i gets floor(M w_i) or
    ceil(M w_i) children."""
    m = len(weights)
    inv_m = 1.0 / float(m)
    u = uniform * inv_m
    c = weights[0]
    i = 0
    ancestors: list[int] = []
    for _ in range(m):
        while i < m - 1 and u > c:
            i += 1
            c += weights[i]
        ancestors.append(i)
        u += inv_m
    return ancestors


def pose_statistics(poses: Sequence[Pose], weights: Sequence[float]) -> tuple[Pose, list[float]]:
    """Weighted mean, with the circular mean for the heading, and standard deviations."""
    x = y = s_sin = s_cos = 0.0
    for p, w in zip(poses, weights, strict=True):
        x += w * p.x
        y += w * p.y
        s_sin += w * math.sin(p.theta)
        s_cos += w * math.cos(p.theta)
    theta = math.atan2(s_sin, s_cos)
    var_x = var_y = var_t = 0.0
    for p, w in zip(poses, weights, strict=True):
        dx = p.x - x
        dy = p.y - y
        dt = wrap(p.theta - theta)
        var_x += w * (dx * dx)
        var_y += w * (dy * dy)
        var_t += w * (dt * dt)
    return Pose(x, y, theta), [math.sqrt(var_x), math.sqrt(var_y), math.sqrt(var_t)]
