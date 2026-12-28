"""fastslam_1 — FastSLAM 1.0 (Montemerlo, Thrun, Koller & Wegbreit, AAAI 2002), with known
and with unknown data association. A Rao-Blackwellized particle filter: the trajectory is
represented by particles, and because the landmarks are conditionally independent given the
trajectory, every particle carries one 2×2 EKF per landmark instead of one covariance over
the map.

- STATE: M particles. Particle i holds a pose, a weight and its OWN map, a persistent
  balanced binary tree whose leaves are the landmark Gaussians N(μ, Σ). With known ids the
  id → slot table is shared, because all particles see the same ids. Slots are handed out in
  order of first observation, as in ekf_slam.
- PREDICT: the proposal is the motion model alone, x' = x ⊕ (u + ε). The observation does
  not enter it. That is the difference to FastSLAM 2.0.
- KNOWN id: EKF update of that one leaf at the particle's own pose, and the weight is
  multiplied by the Gaussian likelihood N(z; ẑ, S), S = BΣBᵀ + R, evaluated BEFORE the
  update.
- NEW id: μ is the back-projected observation, Σ = B⁻¹RB⁻ᵀ. With a flat prior on the
  landmark the likelihood of this observation is the same for every particle, so the weight
  does not change.
- NO id (`detections`): every particle associates on its own. For each detection it takes the
  landmark of its map with the largest likelihood N(z; ẑ, S), or adds a new landmark if none
  exceeds `new_landmark_likelihood`. That density is also the weight factor of a new
  landmark: particles may disagree on whether a landmark is new, so the constant no longer
  cancels. The candidates are the landmarks known before the step. Particles then hold
  different numbers of landmarks, and a landmark's id is its slot in that particle's map.
- RESAMPLE: systematic, when N_eff = 1/Σw² < resample_threshold · M, and only in steps that
  changed a weight. Copying a particle copies the reference to its tree, not the tree.
- READOUT: pose = weighted mean (heading through atan2 of the sin/cos sums) with the
  standard deviations of the cloud. Landmarks = mean and standard deviation of the mixture
  Σ_i w_i N(μ_i, Σ_i), the marginal of the estimated posterior. Without ids the maps have no
  common landmarks to average, so the map of the particle with the largest weight (ties: the
  smallest index) is reported and no landmark error is scored.

DRAW ORDER (part of the contract). The stream is Rng(seed), separate from the simulator's.
  t = 0  no draw: the start pose is known, all particles start there.
  t ≥ 1  for i = 0..M−1: gaussian ε_x, gaussian ε_y, gaussian ε_θ (two uniforms each);
         afterwards ONE uniform, only if this step resamples.
Observations never draw. All sums run over ascending particle index, observations are
processed in the order in which the simulator emits them.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..core.estimator import Capability, Estimator
from ..core.geometry import pose_compose, robot_to_world, wrap
from ..core.params import ParamSet
from ..core.rng import Rng
from ..core.trace import TraceRecorder
from ..core.types import (
    Detection,
    EstimateResult,
    LandmarkEstimate,
    LandmarkObs,
    Pose,
    Step,
    Twist,
)


@dataclass(frozen=True)
class LandmarkGaussian:
    """One leaf: mean (x, y) and the three distinct entries of the 2×2 covariance."""

    x: float
    y: float
    s00: float
    s01: float
    s11: float


@dataclass(frozen=True)
class Branch:
    """Inner node. Never modified after construction, so particles can share it."""

    left: Node
    right: Node


Node = LandmarkGaussian | Branch | None


@dataclass(frozen=True)
class LandmarkTree:
    """The map of one particle: slot → Gaussian, a persistent complete binary tree.

    Changing a leaf creates the `depth` inner nodes on the path to it and shares every
    other subtree with the old tree, which stays valid (Montemerlo et al. 2002, Fig. 3).
    Hence O(log N) per update and O(1) to copy a map when resampling."""

    root: Node = None
    depth: int = 0  # leaves sit at this depth; capacity 2**depth
    size: int = 0

    def get(self, slot: int) -> LandmarkGaussian:
        node = self.root
        for level in range(self.depth - 1, -1, -1):
            assert isinstance(node, Branch)
            node = node.right if (slot >> level) & 1 else node.left
        assert isinstance(node, LandmarkGaussian)
        return node

    def replaced(self, slot: int, leaf: LandmarkGaussian) -> LandmarkTree:
        return LandmarkTree(_with_leaf(self.root, self.depth, slot, leaf), self.depth, self.size)

    def appended(self, leaf: LandmarkGaussian) -> LandmarkTree:
        root, depth = self.root, self.depth
        if self.size == 1 << depth:  # full: the old tree becomes the left half
            root, depth = Branch(root, None), depth + 1
        return LandmarkTree(_with_leaf(root, depth, self.size, leaf), depth, self.size + 1)


def _with_leaf(node: Node, level: int, slot: int, leaf: LandmarkGaussian) -> Node:
    if level == 0:
        return leaf
    left, right = (node.left, node.right) if isinstance(node, Branch) else (None, None)
    if (slot >> (level - 1)) & 1:
        return Branch(left, _with_leaf(right, level - 1, slot, leaf))
    return Branch(_with_leaf(left, level - 1, slot, leaf), right)


class FastSlam1(Estimator):
    """Rao-Blackwellized particle filter: M trajectories, each with its own landmark EKFs."""

    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._m = params.get_int("n_particles")
        self._threshold = params.get_float("resample_threshold")
        self._sigma_xy = params.get_float("sigma_xy")
        self._sigma_theta = params.get_float("sigma_theta")
        sigma_range = params.get_float("sigma_range")
        sigma_bearing = params.get_float("sigma_bearing")
        self._r_range = sigma_range * sigma_range
        self._r_bearing = sigma_bearing * sigma_bearing
        # _corrected drops the factor 1/(2π) of the density, so the threshold does too.
        self._log_new = math.log(2.0 * math.pi * params.get_float("new_landmark_likelihood"))
        self._rng = Rng(params.get_int("seed"))
        self._inv_m = 1.0 / float(self._m)
        start = Pose(
            params.get_float("x0"),
            params.get_float("y0"),
            math.radians(params.get_float("theta_deg")),
        )
        self._particles = [start] * self._m
        self._w = [self._inv_m] * self._m
        self._maps = [LandmarkTree()] * self._m
        self._slot_of: dict[int, int] = {}  # landmark id -> slot, in order of first observation
        self._associating = False  # True once detections without id arrive
        self._poses: list[Pose] = []

    @property
    def name(self) -> str:
        return "fastslam_1"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.LANDMARKS, Capability.DETECTIONS}

    # --- predict --------------------------------------------------------------

    def _move(self, u: Twist) -> None:
        for i in range(self._m):
            ex = self._rng.gaussian(0.0, self._sigma_xy)
            ey = self._rng.gaussian(0.0, self._sigma_xy)
            et = self._rng.gaussian(0.0, self._sigma_theta)
            self._particles[i] = pose_compose(
                self._particles[i], Twist(u.dx + ex, u.dy + ey, u.dtheta + et)
            )

    # --- landmark EKFs --------------------------------------------------------

    def _initial(self, pose: Pose, z: Detection) -> LandmarkGaussian:
        """Back-projection. In the world frame B⁻¹RB⁻ᵀ has the variance σ_r² along the line
        of sight and r²σ_b² across it."""
        x, y = robot_to_world(
            (z.range * math.cos(z.bearing), z.range * math.sin(z.bearing)), pose
        )
        phi = pose.theta + z.bearing
        c = math.cos(phi)
        s = math.sin(phi)
        across = (z.range * z.range) * self._r_bearing
        return LandmarkGaussian(
            x,
            y,
            self._r_range * (c * c) + across * (s * s),
            (self._r_range - across) * (c * s),
            self._r_range * (s * s) + across * (c * c),
        )

    def _corrected(
        self, pose: Pose, lm: LandmarkGaussian, z: Detection
    ) -> tuple[LandmarkGaussian, float]:
        """EKF update of one landmark at a known pose. Returns the new Gaussian and
        log N(z; ẑ, S) up to the constant −log 2π, which is common to all particles."""
        dx = lm.x - pose.x
        dy = lm.y - pose.y
        r = math.sqrt(dx * dx + dy * dy)
        # B = ∂h/∂l, rows (range, bearing).
        b00 = dx / r
        b01 = dy / r
        b10 = -b01 / r
        b11 = b00 / r
        y_r = z.range - r
        y_b = wrap(z.bearing - wrap(math.atan2(dy, dx) - pose.theta))
        # G = ΣBᵀ, S = BG + R.
        g00 = lm.s00 * b00 + lm.s01 * b01
        g01 = lm.s00 * b10 + lm.s01 * b11
        g10 = lm.s01 * b00 + lm.s11 * b01
        g11 = lm.s01 * b10 + lm.s11 * b11
        s00 = (b00 * g00 + b01 * g10) + self._r_range
        s01 = b00 * g01 + b01 * g11
        s11 = (b10 * g01 + b11 * g11) + self._r_bearing
        det = s00 * s11 - s01 * s01
        k00 = (g00 * s11 - g01 * s01) / det
        k01 = (g01 * s00 - g00 * s01) / det
        k10 = (g10 * s11 - g11 * s01) / det
        k11 = (g11 * s00 - g10 * s01) / det
        # Joseph form, which stays positive semidefinite under rounding: A = I − KB.
        a00 = 1.0 - (k00 * b00 + k01 * b10)
        a01 = -(k00 * b01 + k01 * b11)
        a10 = -(k10 * b00 + k11 * b10)
        a11 = 1.0 - (k10 * b01 + k11 * b11)
        m00 = a00 * lm.s00 + a01 * lm.s01
        m01 = a00 * lm.s01 + a01 * lm.s11
        m10 = a10 * lm.s00 + a11 * lm.s01
        m11 = a10 * lm.s01 + a11 * lm.s11
        rr = self._r_range
        rb = self._r_bearing
        updated = LandmarkGaussian(
            lm.x + (k00 * y_r + k01 * y_b),
            lm.y + (k10 * y_r + k11 * y_b),
            (m00 * a00 + m01 * a01) + (rr * (k00 * k00) + rb * (k01 * k01)),
            (m00 * a10 + m01 * a11) + (rr * (k00 * k10) + rb * (k01 * k11)),
            (m10 * a10 + m11 * a11) + (rr * (k10 * k10) + rb * (k11 * k11)),
        )
        d2 = ((s11 * (y_r * y_r) - 2.0 * (s01 * (y_r * y_b))) + s00 * (y_b * y_b)) / det
        return updated, -0.5 * (d2 + math.log(det))

    def _observe(self, observations: tuple[LandmarkObs, ...]) -> bool:
        """Update every particle's map and weight. True if a weight could have changed."""
        log_like = [0.0] * self._m
        weighted = False
        for obs in observations:  # ascending id
            z = Detection(obs.bearing, obs.range)
            slot = self._slot_of.get(obs.id)
            if slot is None:
                self._slot_of[obs.id] = len(self._slot_of)
                for i in range(self._m):
                    self._maps[i] = self._maps[i].appended(self._initial(self._particles[i], z))
                continue
            weighted = True
            for i in range(self._m):
                leaf, ll = self._corrected(self._particles[i], self._maps[i].get(slot), z)
                self._maps[i] = self._maps[i].replaced(slot, leaf)
                log_like[i] += ll
        if weighted:
            self._reweight(log_like)
        return weighted

    def _associate(self, detections: tuple[Detection, ...]) -> bool:
        """Like _observe, but every particle decides which landmark each detection is."""
        self._associating = True
        log_like = [0.0] * self._m
        weighted = False
        for i, pose in enumerate(self._particles):
            tree = self._maps[i]
            candidates = tree.size
            weighted = weighted or (candidates > 0 and len(detections) > 0)
            for z in detections:
                best = self._log_new
                match: tuple[int, LandmarkGaussian] | None = None
                for slot in range(candidates):
                    leaf, ll = self._corrected(pose, tree.get(slot), z)
                    if ll > best:
                        best = ll
                        match = (slot, leaf)
                tree = tree.appended(self._initial(pose, z)) if match is None else (
                    tree.replaced(*match)
                )
                log_like[i] += best
            self._maps[i] = tree
        if weighted:
            self._reweight(log_like)
        return weighted

    def _reweight(self, log_like: list[float]) -> None:
        """w ← w·exp(ll), normalized. Subtracting the maximum first keeps exp from
        underflowing for all particles at once."""
        top = max(log_like)
        raw = [self._w[i] * math.exp(log_like[i] - top) for i in range(self._m)]
        total = 0.0
        for v in raw:
            total += v
        if total > 0.0:  # 0 only if every particle with weight left underflows
            self._w = [v / total for v in raw]

    # --- resampling -----------------------------------------------------------

    def _resample(self) -> list[int] | None:
        """Systematic resampling below the threshold. Returns the ancestor of every new
        particle, or None if the set was kept."""
        square = 0.0
        for v in self._w:
            square += v * v
        if 1.0 / square >= self._threshold * float(self._m):
            return None
        u = self._rng.uniform01() * self._inv_m
        c = self._w[0]
        i = 0
        ancestors: list[int] = []
        for _ in range(self._m):
            while i < self._m - 1 and u > c:
                i += 1
                c += self._w[i]
            ancestors.append(i)
            u += self._inv_m
        self._particles = [self._particles[a] for a in ancestors]
        self._maps = [self._maps[a] for a in ancestors]
        self._w = [self._inv_m] * self._m
        return ancestors

    # --- readout --------------------------------------------------------------

    def _pose(self) -> tuple[Pose, list[float]]:
        x = y = s_sin = s_cos = 0.0
        for p, w in zip(self._particles, self._w, strict=True):
            x += w * p.x
            y += w * p.y
            s_sin += w * math.sin(p.theta)
            s_cos += w * math.cos(p.theta)
        theta = math.atan2(s_sin, s_cos)
        var_x = var_y = var_t = 0.0
        for p, w in zip(self._particles, self._w, strict=True):
            dx = p.x - x
            dy = p.y - y
            dt = wrap(p.theta - theta)
            var_x += w * (dx * dx)
            var_y += w * (dy * dy)
            var_t += w * (dt * dt)
        return Pose(x, y, theta), [math.sqrt(var_x), math.sqrt(var_y), math.sqrt(var_t)]

    def _ids(self, tree: LandmarkTree) -> range | list[int]:
        """The landmark id of every slot of one particle's map."""
        return range(tree.size) if self._associating else list(self._slot_of)

    def _landmarks(self) -> tuple[LandmarkEstimate, ...]:
        """Mean and standard deviations of the mixture: the average of the covariances
        plus the spread of the means. Without ids, the map of the best particle."""
        if self._associating:
            tree = self._maps[self._w.index(max(self._w))]
            return tuple(
                LandmarkEstimate(slot, lm.x, lm.y, math.sqrt(lm.s00), math.sqrt(lm.s11))
                for slot, lm in ((slot, tree.get(slot)) for slot in range(tree.size))
            )
        out: list[LandmarkEstimate] = []
        for lm_id, slot in self._slot_of.items():
            leaves = [tree.get(slot) for tree in self._maps]
            x = y = 0.0
            for lm, w in zip(leaves, self._w, strict=True):
                x += w * lm.x
                y += w * lm.y
            var_x = var_y = 0.0
            for lm, w in zip(leaves, self._w, strict=True):
                dx = lm.x - x
                dy = lm.y - y
                var_x += w * (lm.s00 + dx * dx)
                var_y += w * (lm.s11 + dy * dy)
            out.append(LandmarkEstimate(lm_id, x, y, math.sqrt(var_x), math.sqrt(var_y)))
        return tuple(out)

    # --- lifecycle ------------------------------------------------------------

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        if step.odom is not None:
            self._move(step.odom)
        if step.detections is not None:
            weighted = self._associate(step.detections)
        else:
            weighted = self._observe(step.obs or ())
        ancestors = self._resample() if weighted else None
        pose, cov = self._pose()
        self._poses.append(pose)
        if recorder is not None:
            recorder.pose_estimated(step.t, pose, cov)
            recorder.particles_updated(
                step.t,
                [(p.x, p.y, p.theta, w) for p, w in zip(self._particles, self._w, strict=True)],
                ancestors,
            )
            recorder.particle_maps_updated(
                step.t,
                [
                    [(lm_id, tree.get(slot).x, tree.get(slot).y)
                     for slot, lm_id in enumerate(self._ids(tree))]
                    for tree in self._maps
                ],
            )
            recorder.landmarks_updated(step.t, self._landmarks())

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        # Slots are not ground-truth ids, so without ids there is nothing to score by id.
        landmarks = None if self._associating else self._landmarks()
        return EstimateResult(poses=tuple(self._poses), landmarks=landmarks)
