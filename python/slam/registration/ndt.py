"""ndt — Normal Distributions Transform (Biber & Strasser, IROS 2003) as pairwise scan matching.

The reference scan is summarized by one normal distribution per grid cell, and the arriving
scan is scored against these distributions without pairing points. Like Icp, this estimator
reads no odometry: step 0 adopts the declared start pose (x0/y0/theta_deg) and every later
step composes one recovered SE(2) element onto the running estimate.

THE FIELD. As in the paper, four grids overlap. Three of them are shifted by half a cell in x,
in y and in both, so a point near the border of one cell lies near the middle of another, and
the score has no gaps between the cells. A cell with fewer than 3 points stores nothing. Every
other cell k stores μ_k = (1/n)Σ x_j and the scatter S_k = Σ_j (x_j − μ_k)(x_j − μ_k)ᵗ, whose
smaller eigenvalue is raised to 0.001 of the larger one, the bound of the paper: points on one
line would otherwise give a singular matrix. The score sums, over the source points and the
four grids, the Gaussian of the cell in which the transformed point lies:

    score(a) = Σ_i Σ_grid exp(−½ · qᵀ S⁻¹ q),   q = R(φ)x_i + t − μ,   a = (t, φ)

The paper uses the covariance Σ = S/n. The scatter S = nΣ makes each Gaussian √n times wider,
so that a step of 0.25 m still ends where the score has a slope. Over 40 seeds the median ATE
on room02_diagonal is 0.021 m with S and 0.033 m with Σ, and on room01_straight 0.039 m and
0.20 m.

THE SOLVE. f = −score; with E = exp(−½qᵀS⁻¹q) and u_j = (S⁻¹q)·J_j for J_1 = e₁, J_2 = e₂,
J_3 = ∂R(φ)x/∂φ, the gradient is g_j = Σ E·u_j and the Hessian H_jk = Σ E(−u_j u_k + W_jk) with
W_jk = ∂u_j/∂a_k. The step solves (H + λI)Δ = −g by Cramer's rule; λ starts at lam0 and doubles
while a leading principal minor of H + λI is not positive, which ends because every entry of H
is finite. Δ is accepted only on a strict improvement of the score and is halved otherwise; if
max|Δ| ≤ eps without any improvement, the current estimate is returned. It is a local solution
and need not be the true motion. An empty scan returns the identity twist.

The order of all sums is fixed (source points in scan order, then the four grids), so that C++
and Python agree to the last bit. The sums are explicit loops: from CPython 3.12 the builtin
sum() compensates rounding errors, which plain accumulation in C++ does not.
"""

from __future__ import annotations

import math

from ..core.estimator import Capability, Estimator
from ..core.geometry import pose_compose
from ..core.params import ParamSet
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, Point, Pose, Step, Twist

# One cell's distribution: (μx, μy, Sxx, Sxy, Syy, det S).
CellDist = tuple[float, float, float, float, float, float]
# One grid: its shift in x and y, and the distributions keyed by (floor((x + shift_x)/cell), ...).
Grid = tuple[float, float, dict[tuple[int, int], CellDist]]

# Smallest ratio of the two eigenvalues of S.
_MIN_RATIO = 0.001


def _bounded(sxx: float, sxy: float, syy: float) -> tuple[float, float, float]:
    """S with its smaller eigenvalue raised to _MIN_RATIO of the larger one."""
    middle = (sxx + syy) / 2.0
    half = (sxx - syy) / 2.0
    radius = math.sqrt(half * half + sxy * sxy)
    large, small = middle + radius, middle - radius
    if small >= _MIN_RATIO * large:
        return sxx, sxy, syy
    # (large I - S) / (large - small) projects onto the eigenvector of the smaller eigenvalue.
    add = (_MIN_RATIO * large - small) / (large - small)
    return sxx + add * (large - sxx), sxy - add * sxy, syy + add * (large - syy)


def build_ndt(points: tuple[Point, ...], cell_size: float) -> tuple[Grid, ...]:
    """The four overlapping grids. A cell with fewer than 3 points stores no distribution, and
    neither does one whose points all coincide."""
    half = cell_size / 2.0
    return tuple(
        (sx, sy, _build_grid(points, cell_size, sx, sy))
        for sx, sy in ((0.0, 0.0), (half, 0.0), (0.0, half), (half, half))
    )


def _build_grid(
    points: tuple[Point, ...], cell_size: float, shift_x: float, shift_y: float
) -> dict[tuple[int, int], CellDist]:
    buckets: dict[tuple[int, int], list[Point]] = {}
    for p in points:
        key = (math.floor((p[0] + shift_x) / cell_size), math.floor((p[1] + shift_y) / cell_size))
        buckets.setdefault(key, []).append(p)
    dists: dict[tuple[int, int], CellDist] = {}
    for key, pts in buckets.items():
        n = len(pts)
        if n < 3:
            continue
        mx = 0.0
        my = 0.0
        for (x, y) in pts:
            mx += x
            my += y
        mx /= n
        my /= n
        sxx = 0.0
        syy = 0.0
        sxy = 0.0
        for (x, y) in pts:
            dx = x - mx
            dy = y - my
            sxx += dx * dx
            syy += dy * dy
            sxy += dx * dy
        if sxx + syy == 0.0:
            continue
        sxx, sxy, syy = _bounded(sxx, sxy, syy)
        det = sxx * syy - sxy * sxy
        dists[key] = (mx, my, sxx, sxy, syy, det)
    return dists


def ndt_score(
    source: tuple[Point, ...],
    grids: tuple[Grid, ...],
    cell_size: float,
    ax: float,
    ay: float,
    ang: float,
) -> float:
    """score(a). A point that lies in a cell without a distribution contributes 0. The quadratic
    form is (dxq·u1 + dyq·u2)/2 with u = S⁻¹q, which the gradient in ndt_step differentiates."""
    s = 0.0
    c = math.cos(ang)
    sn = math.sin(ang)
    for (qx_, qy_) in source:
        x = c * qx_ - sn * qy_ + ax
        y = sn * qx_ + c * qy_ + ay
        for shift_x, shift_y, dists in grids:
            d = dists.get((math.floor((x + shift_x) / cell_size),
                           math.floor((y + shift_y) / cell_size)))
            if d is None:
                continue
            mx, my, sxx, sxy, syy, det = d
            ixx = syy / det
            iyy = sxx / det
            ixy = -sxy / det
            dxq = x - mx
            dyq = y - my
            u1 = ixx * dxq + ixy * dyq
            u2 = ixy * dxq + iyy * dyq
            s += math.exp(-(dxq * u1 + dyq * u2) / 2.0)
    return s


def ndt_step(
    source: tuple[Point, ...],
    target: tuple[Point, ...],
    cell_size: float,
    lam0: float,
    eps: float,
    max_iters: int,
) -> Twist:
    """One NDT solve: the SE(2) element carrying `source` onto the field of `target`."""
    if not source or not target:
        return Twist(0.0, 0.0, 0.0)
    grids = build_ndt(target, cell_size)
    ax = 0.0
    ay = 0.0
    ang = 0.0
    for _ in range(max_iters):
        g = [0.0] * 3
        h = [[0.0] * 3 for _ in range(3)]
        ca = math.cos(ang)
        sa = math.sin(ang)
        for (qx_, qy_) in source:  # ascending scan order — fixed
            x = ca * qx_ - sa * qy_ + ax
            y = sa * qx_ + ca * qy_ + ay
            for shift_x, shift_y, dists in grids:
                d = dists.get((math.floor((x + shift_x) / cell_size),
                               math.floor((y + shift_y) / cell_size)))
                if d is None:
                    continue
                mx, my, sxx, sxy, syy, det = d
                ixx = syy / det
                iyy = sxx / det
                ixy = -sxy / det
                dxq = x - mx
                dyq = y - my
                u1 = ixx * dxq + ixy * dyq
                u2 = ixy * dxq + iyy * dyq
                e = math.exp(-(dxq * u1 + dyq * u2) / 2.0)
                j3x = -sa * qx_ - ca * qy_
                j3y = ca * qx_ - sa * qy_
                qddx = -(ca * qx_ - sa * qy_)
                qddy = -(sa * qx_ + ca * qy_)
                u3 = j3x * u1 + j3y * u2
                w11 = ixx
                w12 = ixy
                w22 = iyy
                w13 = ixx * j3x + ixy * j3y
                w23 = ixy * j3x + iyy * j3y
                w33 = (qddx * u1 + qddy * u2) + (
                    j3x * (ixx * j3x + ixy * j3y) + j3y * (ixy * j3x + iyy * j3y)
                )
                g[0] += e * u1
                g[1] += e * u2
                g[2] += e * u3
                h[0][0] += e * (-u1 * u1 + w11)
                h[0][1] = h[1][0] = h[0][1] + e * (-u1 * u2 + w12)
                h[0][2] = h[2][0] = h[0][2] + e * (-u1 * u3 + w13)
                h[1][1] += e * (-u2 * u2 + w22)
                h[1][2] = h[2][1] = h[1][2] + e * (-u2 * u3 + w23)
                h[2][2] += e * (-u3 * u3 + w33)
        lam = lam0
        while True:
            hl = [[h[i][j] + (lam if i == j else 0.0) for j in range(3)] for i in range(3)]
            m1 = hl[0][0]
            m2 = hl[0][0] * hl[1][1] - hl[0][1] * hl[1][0]
            det = (
                hl[0][0] * (hl[1][1] * hl[2][2] - hl[1][2] * hl[2][1])
                - hl[0][1] * (hl[1][0] * hl[2][2] - hl[1][2] * hl[2][0])
                + hl[0][2] * (hl[1][0] * hl[2][1] - hl[1][1] * hl[2][0])
            )
            if m1 > 0.0 and m2 > 0.0 and det > 0.0:
                break
            lam *= 2.0
        step = [0.0, 0.0, 0.0]
        for k in range(3):
            a_mat = [[hl[i][j] for j in range(3)] for i in range(3)]
            for i in range(3):
                a_mat[i][k] = -g[i]
            num = (
                a_mat[0][0] * (a_mat[1][1] * a_mat[2][2] - a_mat[1][2] * a_mat[2][1])
                - a_mat[0][1] * (a_mat[1][0] * a_mat[2][2] - a_mat[1][2] * a_mat[2][0])
                + a_mat[0][2] * (a_mat[1][0] * a_mat[2][1] - a_mat[1][1] * a_mat[2][0])
            )
            step[k] = num / det
        s_cur = ndt_score(source, grids, cell_size, ax, ay, ang)
        d0, d1, d2 = step
        while True:
            if ndt_score(source, grids, cell_size, ax + d0, ay + d1, ang + d2) > s_cur:
                break  # strict improvement — accept
            if max(abs(d0), abs(d1), abs(d2)) <= eps:
                return Twist(ax, ay, ang)  # fixed point: no halving level improves
            d0 /= 2.0
            d1 /= 2.0
            d2 /= 2.0
        ax += d0
        ay += d1
        ang += d2
        if max(abs(d0), abs(d1), abs(d2)) <= eps:
            break
    return Twist(ax, ay, ang)


class Ndt(Estimator):
    """Normal Distributions Transform scan matching on the staircase scenario; the pose
    is the declared start pose composed with every recovered twist (odometry never read)."""

    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._x0 = params.get_float("x0")
        self._y0 = params.get_float("y0")
        self._theta_deg = params.get_float("theta_deg")
        self._cell_size = params.get_float("cell_size")
        self._lam0 = params.get_float("lam0")
        self._eps = params.get_float("eps")
        self._max_iters = params.get_int("max_iters")
        self._pose: Pose | None = None  # set at t = 0 to the declared start pose
        self._prev: tuple[Point, ...] | None = None  # the previous step's scan
        self._poses: list[Pose] = []  # readout history (index == step t)

    @property
    def name(self) -> str:
        return "ndt"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.BEAM}

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        """t = 0 adopts the declared start pose (registration measures RELATIVE
        motion — same convention as Icp). Every later step scores the arriving scan
        against the previous scan's field and composes the recovered twist; Step.odom
        is never read. A step without a scan carries the estimate forward untouched."""
        if self._pose is None:
            self._pose = Pose(self._x0, self._y0, math.radians(self._theta_deg))
            self._prev = step.scan if step.scan is not None else ()
        else:
            twist = ndt_step(
                step.scan if step.scan is not None else (),
                self._prev if self._prev is not None else (),
                self._cell_size, self._lam0, self._eps, self._max_iters,
            )
            self._pose = pose_compose(self._pose, twist)
            if step.scan is not None:
                self._prev = step.scan
        self._poses.append(self._pose)
        if recorder is not None:
            # No covariance — NDT carries no uncertainty model (that is what the
            # filter_based section adds on top of this).
            recorder.pose_estimated(step.t, self._pose)

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        return EstimateResult(poses=tuple(self._poses))
