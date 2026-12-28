"""grid_mapping — log-odds occupancy mapping over GIVEN odometry (Thrun, Burgard &
Fox 2005 ch. 9; occupancy grids go back to Moravec & Elfes, ICRA 1985, and Elfes, IEEE
Computer 1989).

This is the mapping part of the filtering section: the histogram filter put its belief
over the ROBOT on a given map; this puts a belief over the MAP on a given pose.
The recursion per cell is the same Bayes product, but cells are independent (the
naive independence assumption IS the model) so each keeps one scalar log-odds:

    l_t(m) = l_{t−1}(m) + log p(z_t | m occupied)/p(z_t | m free)

- INVERSE MODEL: a scan point is an endpoint, so it says two things — the cell it
  lands in was OCCUPIED (probability p_hit) and every cell before it along the ray
  was FREE (probability p_free = p_hit, symmetric by contract). A missed beam emits
  no point, so it updates NOTHING: unknown cells keep their prior log-odds 0
  (= probability 0.5, which never counts as occupied). With a symmetric model both
  increments carry the same magnitude L = log(p/(1−p)): hit +L, pass-through −L.
  A noisy endpoint that lands one cell short of the wall is not special-cased —
  that free cell collects −log-odds from every beam passing through it on the way
  to real walls, so a few stray hits never flip it.
- POSE IS GIVEN: this section does not estimate pose — it integrates the scenario's
  NOISELESS odometry onto a DECLARED initial pose (x0/y0/theta_deg parameters). The
  anchor equals the ground-truth start bit-for-bit, so every estimated pose equals
  its ground truth up to float rounding and ATE/RPE read ~0: this page is about the
  map, not the pose. What blurs a real mapping-while-localizing run (drift smearing
  walls) is what the filter_based section adds on top — here the residual blur is
  only σ_range noise on each endpoint landing inside or one cell short of a face.
- WHY IoU < 1 ANYWAY: thick obstacles' interiors and fully enclosed corner cells
  are physically unobservable (a beam stops at the first occupied cell it enters),
  so those cells keep their prior forever. unknown is not occupied.
- RAY → CELLS (core/occupancy): the segment from the estimated pose point to the
  endpoint point, walked cell-by-cell in traversal order with the same DDA step
  rule as the simulator's raycast (tie takes Y; an axis whose delta is 0 never
  steps). The endpoint's cell is the hit cell (+L); cells before it get −L. If the
  walk leaves the raster before reaching the endpoint's cell, the last in-bounds
  cell absorbs the +L — beyond the raster no cell exists to update. A point whose
  start cell itself is off-raster updates nothing (impossible with exact pose).

Everything below is a fixed operation order so C++ mirrors it bit-for-bit: points
in scan order, cells near→far per walk, per-cell accumulation in arrival order,
touched set emitted row-major sorted.
"""

from __future__ import annotations

import math

import numpy as np

from ..core.estimator import Capability, Estimator
from ..core.geometry import pose_compose
from ..core.occupancy import add_scan
from ..core.params import ParamSet
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, LogOddsGrid, Pose, Step


class GridMapping(Estimator):
    """Independent per-cell log-odds occupancy over odometry-integrated poses."""

    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._p_hit = params.get_float("p_hit")
        self._x0 = params.get_float("x0")
        self._y0 = params.get_float("y0")
        self._theta_deg = params.get_float("theta_deg")
        # The single log-odds increment magnitude (symmetric model, module docstring).
        self._logit = math.log(self._p_hit / (1.0 - self._p_hit))
        self._l: np.ndarray | None = None  # float64 [H, W], prior 0.0 everywhere
        self._poses: list[Pose] = []

    @property
    def name(self) -> str:
        return "grid_mapping"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.BEAM}

    # --- update -------------------------------------------------------------

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        """Integrate odometry onto the anchor pose, push every scan point's segment
        into the log-odds field, then emit this step's events (pose first, map diff
        second — same event order as the filtering section)."""
        episode = self.episode
        assert episode is not None
        grid = episode.grid
        if self._l is None:  # first update: allocate on the ground-truth raster
            self._l = np.zeros((grid.height, grid.width), dtype=np.float64)

        if step.odom is None:  # t = 0 — the declared anchor IS the pose
            pose = Pose(self._x0, self._y0, math.radians(self._theta_deg))
        else:
            pose = pose_compose(self._poses[-1], step.odom)
        self._poses.append(pose)

        if step.scan is not None:
            field = self._l
            touched = add_scan(field, grid, pose, step.scan, self._logit)
            if recorder is not None:
                recorder.pose_estimated(step.t, pose)
                recorder.map_updated(step.t, [(r, c, float(field[r][c])) for r, c in touched])
            return
        if recorder is not None:  # no scan (impossible on beam scenarios, handled anyway)
            recorder.pose_estimated(step.t, pose)

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        episode = self.episode
        assert episode is not None and self._l is not None
        return EstimateResult(
            poses=tuple(self._poses),
            grid=LogOddsGrid(
                resolution=episode.grid.resolution,
                origin=episode.grid.origin,
                log_odds=self._l,
            ),
        )
