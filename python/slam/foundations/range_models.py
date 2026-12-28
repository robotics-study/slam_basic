"""Measurement models of a range scan in a known map.

- Beam model: a four-part mixture around the range that a ray cast predicts, with EM for its
  parameters (Thrun, Burgard & Fox, Probabilistic Robotics, ch. 6; Fox, Burgard & Thrun 1999).
- Likelihood field: the distance of the end point to the nearest obstacle, read from a table.
  The table is the exact Euclidean distance transform of Felzenszwalb & Huttenlocher (2012).
- Scan correlation: the correlation coefficient between the cells that the scan observes and
  the same cells of the map.

A scan is a list of (bearing, range); a beam without an echo has the range ``r_max``.
C++ mirror: foundations/range_models.hpp.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from ..core.rng import Rng
from ..core.sim import raycast
from ..core.stats import normal_cdf
from ..core.types import Pose, ScanGrid

Scan = Sequence[tuple[float, float]]
Field = list[list[float]]

# EM divides by the readings assigned to a component. One reading that a component explains
# alone would drive sigma to 0 and the likelihood to infinity.
_SIGMA_MIN = 1e-3
_RATE_MIN = 1e-6
_RATE_MAX = 1e3


# --- beam model ---


@dataclass(frozen=True)
class BeamModel:
    """Mixture weights (sum 1), sigma of a correct reading (m), rate of unexpected obstacles
    (1/m) and the maximum range (m)."""

    hit: float
    short: float
    maximum: float
    random: float
    sigma: float
    rate: float
    r_max: float


def beam_components(r: float, expected: float, m: BeamModel) -> list[float]:
    """The four weighted parts of p(r | expected), in the order of the weights.

    r_max carries a point mass. The value there is a probability, below r_max a density in
    1/m, and the integral over [0, r_max) plus the point mass is 1."""
    if r >= m.r_max:
        return [0.0, 0.0, m.maximum, 0.0]
    z = (r - expected) / m.sigma
    inside = normal_cdf((m.r_max - expected) / m.sigma) - normal_cdf(-expected / m.sigma)
    hit = math.exp(-0.5 * z * z) / (math.sqrt(2.0 * math.pi) * m.sigma * inside)
    short = 0.0
    if r < expected:
        short = m.rate * math.exp(-m.rate * r) / -math.expm1(-m.rate * expected)
    return [m.hit * hit, m.short * short, 0.0, m.random / m.r_max]


def beam_density(r: float, expected: float, m: BeamModel) -> float:
    a, b, c, d = beam_components(r, expected, m)
    return a + b + c + d


def sample_range(expected: float, m: BeamModel, rng: Rng) -> float:
    """One reading: first the component, then a value from it."""
    u = rng.uniform01()
    if u < m.hit:
        while True:
            r = rng.gaussian(expected, m.sigma)
            if 0.0 <= r < m.r_max:
                return r
    if u < m.hit + m.short:
        return -math.log(1.0 + rng.uniform01() * math.expm1(-m.rate * expected)) / m.rate
    if u < m.hit + m.short + m.maximum:
        return m.r_max
    return m.r_max * rng.uniform01()


@dataclass(frozen=True)
class Fit:
    """One EM iterate and the log-likelihood of the readings under it."""

    model: BeamModel
    log_likelihood: float


def _rate(readings: Sequence[tuple[float, float]], weights: Sequence[float]) -> float:
    """The maximizer of the weighted log-likelihood of the truncated exponential.

    Its derivative sum w (1/rate - r - e / (exp(rate e) - 1)) decreases in the rate."""
    lo, hi = _RATE_MIN, _RATE_MAX
    for _ in range(60):
        rate = math.sqrt(lo * hi)
        slope = 0.0
        for (r, e), w in zip(readings, weights, strict=True):
            if w > 0.0:
                # expm1 overflows for a long, dense stretch, where the term is 0.
                rest = e / math.expm1(rate * e) if rate * e < 700.0 else 0.0
                slope += w * (1.0 / rate - r - rest)
        if slope > 0.0:
            lo = rate
        else:
            hi = rate
    return math.sqrt(lo * hi)


def fit_beam_model(
    readings: Sequence[tuple[float, float]], start: BeamModel, iterations: int
) -> list[Fit]:
    """EM on pairs (measured, expected). The result holds the start and every iterate.

    The step for sigma treats the normalizer of the Gaussian as constant, which holds as
    long as the expected ranges stay a few sigma away from 0 and r_max."""
    history: list[Fit] = []
    model = start
    for _ in range(iterations + 1):
        log_likelihood = 0.0
        shares: list[list[float]] = []
        for r, e in readings:
            parts = beam_components(r, e, model)
            total = parts[0] + parts[1] + parts[2] + parts[3]
            if total <= 0.0:
                raise ValueError(f"reading {r} at expected range {e} has zero density")
            log_likelihood += math.log(total)
            shares.append([part / total for part in parts])
        history.append(Fit(model, log_likelihood))
        # sum() rounds differently: it compensates float additions since Python 3.12.
        sums = [0.0] * 4
        for row in shares:
            for k in range(4):
                sums[k] += row[k]
        sigma, rate = model.sigma, model.rate
        if sums[0] > 0.0:
            square = 0.0
            for (r, e), row in zip(readings, shares, strict=True):
                square += row[0] * (r - e) * (r - e)
            sigma = max(math.sqrt(square / sums[0]), _SIGMA_MIN)
        if sums[1] > 0.0:
            rate = _rate(readings, [row[1] for row in shares])
        hit, short, maximum, random = [s / len(readings) for s in sums]
        model = BeamModel(hit, short, maximum, random, sigma, rate, model.r_max)
    return history


def expected_range(grid: ScanGrid, pose: Pose, bearing: float, r_max: float) -> float:
    hit = raycast(grid, pose.x, pose.y, pose.theta + bearing, r_max)
    return r_max if hit is None else hit


def beam_log_likelihood(grid: ScanGrid, pose: Pose, scan: Scan, m: BeamModel) -> float:
    total = 0.0
    for bearing, r in scan:
        total += math.log(beam_density(r, expected_range(grid, pose, bearing, m.r_max), m))
    return total


# --- likelihood field ---


@dataclass(frozen=True)
class FieldModel:
    """Weights of a correct and of a random reading, sigma of the distance (m), maximum range."""

    hit: float
    random: float
    sigma: float
    r_max: float


def _squared_distances(f: Sequence[float]) -> list[float]:
    """min over q of (p - q)^2 + f(q) for every p: the lower envelope of parabolas."""
    parabolas: list[int] = []
    starts: list[float] = []  # starts[k]: where parabola k begins to be the lowest
    for q, height in enumerate(f):
        if height == math.inf:
            continue
        start = -math.inf
        while parabolas:
            v = parabolas[-1]
            start = ((height + q * q) - (f[v] + v * v)) / (2.0 * (q - v))
            if start > starts[-1]:
                break
            parabolas.pop()
            starts.pop()
        parabolas.append(q)
        starts.append(start)
    if not parabolas:
        return [math.inf] * len(f)
    out: list[float] = []
    k = 0
    for p in range(len(f)):
        while k + 1 < len(starts) and starts[k + 1] < p:
            k += 1
        v = parabolas[k]
        out.append((p - v) * (p - v) + f[v])
    return out


def distance_field(grid: ScanGrid) -> Field:
    """Distance (m) of every cell center to the center of the nearest occupied cell."""
    h, w = grid.height, grid.width
    rows = [
        _squared_distances([0.0 if grid.occupied(r, c) else math.inf for c in range(w)])
        for r in range(h)
    ]
    out = [[0.0] * w for _ in range(h)]
    for c in range(w):
        for r, square in enumerate(_squared_distances([row[c] for row in rows])):
            out[r][c] = grid.resolution * math.sqrt(square)
    return out


def distance_at(grid: ScanGrid, field: Field, x: float, y: float) -> float:
    """Distance (m) of a point to the nearest obstacle surface.

    Bilinear between the four cell centers around the point, so that it is continuous. Half
    a cell separates the center of an occupied cell and its surface. Points outside the map
    take the value at its border."""
    ox, oy = grid.origin
    col = min(max((x - ox) / grid.resolution - 0.5, 0.0), grid.width - 1.0)
    row = min(max(grid.height - 0.5 - (y - oy) / grid.resolution, 0.0), grid.height - 1.0)
    c, r = min(int(col), grid.width - 2), min(int(row), grid.height - 2)
    s, t = col - c, row - r
    top = (1.0 - s) * field[r][c] + s * field[r][c + 1]
    bottom = (1.0 - s) * field[r + 1][c] + s * field[r + 1][c + 1]
    return max((1.0 - t) * top + t * bottom - 0.5 * grid.resolution, 0.0)


def field_log_likelihood(
    grid: ScanGrid, field: Field, pose: Pose, scan: Scan, m: FieldModel
) -> float:
    """Log of the product over beams. A beam without an echo has no end point and is skipped."""
    total = 0.0
    for bearing, r in scan:
        if r >= m.r_max:
            continue
        phi = pose.theta + bearing
        x, y = pose.x + r * math.cos(phi), pose.y + r * math.sin(phi)
        z = distance_at(grid, field, x, y) / m.sigma
        hit = math.exp(-0.5 * z * z) / (math.sqrt(2.0 * math.pi) * m.sigma)
        total += math.log(m.hit * hit + m.random / m.r_max)
    return total


# --- scan correlation ---


def scan_correlation(grid: ScanGrid, pose: Pose, scan: Scan, r_max: float) -> float:
    """Correlation coefficient in [-1, 1] between the scan, drawn into the grid at ``pose``,
    and the map, over the cells that the scan observes. 0 if either side is constant."""
    w = grid.width
    seen = [-1] * (w * grid.height)
    half = 0.5 * grid.resolution

    def mark(x: float, y: float, value: int) -> None:
        r, c = grid.world_to_cell(x, y)
        if grid.in_bounds(r, c):
            seen[r * w + c] = max(seen[r * w + c], value)

    for bearing, reading in scan:
        phi = pose.theta + bearing
        cos, sin = math.cos(phi), math.sin(phi)
        # Points every half cell, up to half a cell before the end point.
        for k in range(int(reading / half)):
            mark(pose.x + k * half * cos, pose.y + k * half * sin, 0)
        if reading < r_max:
            # The echo lies on the surface; half a cell further is inside the obstacle.
            mark(pose.x + (reading + half) * cos, pose.y + (reading + half) * sin, 1)

    n = in_map = in_scan = both = 0
    for i, value in enumerate(seen):
        if value >= 0:
            occupied = grid.occupied(i // w, i % w)
            n += 1
            in_map += occupied
            in_scan += value
            both += occupied and value == 1
    # n^2 times the covariance and the variances of two 0-1 variables: integers, no rounding.
    spread = (in_map * (n - in_map)) * (in_scan * (n - in_scan))
    if spread == 0:
        return 0.0
    return (n * both - in_map * in_scan) / math.sqrt(spread)
