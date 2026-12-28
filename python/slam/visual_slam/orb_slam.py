"""The three tasks of ORB-SLAM on given features (Mur-Artal, Montiel & Tardos, T-RO 31(5),
2015; the stereo version Mur-Artal & Tardos, T-RO 33(5), 2017), one after another.

Tracking predicts the camera with a constant velocity, looks for the points of the local map
near their predicted pixels and computes the pose. Local mapping adds points, removes points
that too few keyframes confirm and adjusts the keyframes that share points with the newest.
Loop closing asks a bag-of-words index for keyframes that look like the newest one, checks
the candidates by a similarity transform between the two sets of points, and distributes the
error over the essential graph. C++ mirror: slam/visual_slam/orb_slam.hpp.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from ..core.bag_of_words import BowVector, InvertedIndex, bow_vector, similarity, train_vocabulary
from ..core.factors import diagonal
from ..core.geometry import pose_minus
from ..core.least_squares import Options, optimize
from ..core.matching import nearest
from ..core.params import ParamSet
from ..core.points import draw_descriptor
from ..core.ransac import ransac
from ..core.reprojection import predict_pixel
from ..core.rng import Rng
from ..core.se3 import act_inverse
from ..core.similarity import (
    DOF,
    Similarity3,
    act,
    align_points,
    from_pose,
    relative_similarity_residual,
    rigid,
    similarity_variable,
    to_similarity,
)
from ..core.similarity import compose as chain
from ..core.similarity import inverse as undo
from ..core.trace import TraceRecorder
from ..core.types import Feature, Pose3, Vec3
from .feature_map import Located, described
from .front_end import VisualEstimator

# Keyframes that a new point has to be seen from, and the number of later keyframes after
# which this is checked (the values of the paper).
_MIN_VIEWS = 3
_TRIAL_KEYFRAMES = 2
# Point pairs that determine a similarity transform.
_SAMPLE = 3


@dataclass(frozen=True)
class Loop:
    """Keyframe `newest` seen again from `earlier`. `corrected` is the camera of `newest`
    in the earlier part of the map, with the scale that its own part has there."""

    earlier: int
    newest: int
    corrected: Similarity3
    pairs: tuple[tuple[int, int], ...]  # (point of the newest part, point of the earlier)


class OrbSlam(VisualEstimator):
    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._radius = params.get_float("search_radius")
        self._shared = params.get_int("covisibility_min")
        self._strong = params.get_int("essential_min")
        self._local = params.get_int("local_keyframes")
        self._closing = params.get_bool("loop_closing")
        self._candidates = params.get_int("loop_candidates")
        self._words = (params.get_int("vocabulary_branching"), params.get_int("vocabulary_depth"))
        self._training = params.get_int("vocabulary_descriptors")
        self._full = params.get_bool("full_adjustment")

    @property
    def name(self) -> str:
        return "orb_slam"

    def _begin(self) -> None:
        super()._begin()
        self.loops: list[Loop] = []
        self.parents: list[int] = []  # of every keyframe in the spanning tree, -1 for the root
        self._born: dict[int, int] = {}  # keyframe that created a point
        self._bows: list[BowVector] = []
        if self._closing:
            # The descriptors of the simulator are random bits, and so are these. The seed is
            # not the one of the scenario: a vocabulary is trained before the images are seen.
            rng = Rng(self.params.get_int("vocabulary_seed"))
            drawn = [draw_descriptor(rng) for _ in range(self._training)]
            branching, depth = self._words
            self._vocabulary = train_vocabulary(drawn, branching, depth, rng)
            self._index = InvertedIndex(self._vocabulary.size)

    # --- covisibility graph ---

    def covisible(self, k: int, least: int) -> list[tuple[int, int]]:
        """(shared points, keyframe) of the keyframes that share at least `least` points
        with k, the largest number first."""
        counts: dict[int, int] = {}
        for p in self.map.keyframes[k].points:
            if p < 0:
                continue
            for other in self.map.points[p].seen:
                if other != k:
                    counts[other] = counts.get(other, 0) + 1
        found = [(n, i) for i, n in counts.items() if n >= least]
        return sorted(found, key=lambda e: (-e[0], e[1]))

    def neighborhood(self, k: int) -> list[int]:
        """k and the keyframes that share the most points with it, ascending."""
        near = self.covisible(k, self._shared)[: self._local]
        return sorted([k] + [i for _, i in near])

    def local_map(self, k: int) -> list[int]:
        """The neighborhood of k and the neighborhoods of its keyframes (K1 and K2 of the
        paper), ascending."""
        return sorted({j for i in self.neighborhood(k) for j in self.neighborhood(i)})

    # --- tracking ---

    def _track(self, features: tuple[Feature, ...], predicted: Pose3) -> Located | None:
        ids = self.map.points_of(self.local_map(len(self.map.keyframes) - 1))
        # The paper refines the predicted pose with all matches at once. With some thirty
        # matches a few wrong ones pull that solution away, so RANSAC removes them first.
        near = self._search(predicted, features, ids)
        found = self.map.locate_from(features, near, self.rng)
        return found if found is not None else self.map.locate(features, ids, self.rng)

    def _search(
        self, pose: Pose3, features: Sequence[Feature], ids: Sequence[int]
    ) -> list[tuple[int, int]]:
        """For every point the feature with the most similar descriptor among those within
        the search radius of its predicted pixel. A feature keeps its best point."""
        s = self.settings
        best: dict[int, tuple[int, int]] = {}
        for p in ids:
            point = self.map.points[p]
            x = act_inverse(pose, point.position)
            if not x[2] > 0.0:
                continue
            u, v = predict_pixel(s.camera, x, False)
            near = [
                f for f, seen in enumerate(features)
                if (seen.u - u) * (seen.u - u) + (seen.v - v) * (seen.v - v)
                <= self._radius * self._radius
            ]  # fmt: skip
            for m in nearest([point.descriptor], [described(features[f]) for f in near]):
                f = near[m.train]
                if m.distance > s.max_hamming or not (
                    float(m.distance) < s.match_ratio * float(m.second)
                ):
                    continue
                if f not in best or m.distance < best[f][0]:
                    best[f] = (m.distance, p)
        return [(f, best[f][1]) for f in sorted(best)]

    # --- local mapping ---

    def _grow(self, k: int, recorder: TraceRecorder | None) -> None:
        self._join(k)
        near = [i for i in self.neighborhood(k) if i != k]
        self.map.associate(k, self.map.points_of([i for i in self.local_map(k) if i != k]))
        if self.settings.stereo:
            self.map.add_stereo_points(k)
        for other in near:
            self.map.triangulate_pair(other, k)
        for p in self.map.points:
            self._born.setdefault(p, k)
        self._cull(k)
        self.map.adjust(self.neighborhood(k))
        if self._closing:
            self._close(k, recorder)

    def _join(self, k: int) -> None:
        """Links every keyframe up to k to the earlier one with the most shared points."""
        for i in range(len(self.parents), k + 1):
            earlier = [j for _, j in self.covisible(i, 1) if j < i]
            self.parents.append(earlier[0] if earlier else i - 1)

    def _cull(self, k: int) -> None:
        for p in [p for p, born in self._born.items() if born + _TRIAL_KEYFRAMES <= k]:
            if p in self.map.points and len(self.map.points[p].seen) < _MIN_VIEWS:
                self.map.remove(p)
            del self._born[p]

    # --- loop closing ---

    def _close(self, k: int, recorder: TraceRecorder | None) -> None:
        for i in range(len(self._bows), k + 1):
            words = self._vocabulary.words(
                [described(f) for f in self.map.keyframes[i].features]
            )
            # Random training descriptors say nothing about how frequent a word is.
            self._bows.append(bow_vector(words, [1.0] * self._vocabulary.size))
            self._index.add(self._bows[i])
        for earlier in self.candidates(k):
            loop = self._verify(earlier, k)
            if loop is None:
                continue
            self.loops.append(loop)
            if recorder is not None:
                a, b = self.map.keyframes[earlier], self.map.keyframes[k]
                recorder.constraint_added(
                    a.step, b.step,
                    pose_minus(self._body(a.pose), self._body(rigid(loop.corrected))), True,
                )  # fmt: skip
            self._correct(loop)
            self._fuse(loop)
            if self._full:
                self.map.adjust(range(len(self.map.keyframes)))
            return

    def candidates(self, k: int) -> list[int]:
        """Earlier keyframes outside the local map that look more like k than the least
        similar of its neighbors in the covisibility graph, the best first."""
        linked = {i for _, i in self.covisible(k, 1)} | set(self.local_map(k))
        near = [i for _, i in self.covisible(k, self._shared)]
        if not near:
            return []
        least = min(similarity(self._bows[k], self._bows[i]) for i in near)
        scores = self._index.scores(self._bows[k])
        found = [i for i in range(k) if i not in linked and scores[i] > 0.0 and scores[i] >= least]
        return sorted(found, key=lambda i: (-scores[i], i))[: self._candidates]

    def _verify(self, earlier: int, k: int) -> Loop | None:
        """The points that keyframe k sees against the points around `earlier`. RANSAC gives
        a similarity transform, and the earlier points then give the pose of camera k."""
        s, points = self.settings, self.map.points
        frame = self.map.keyframes[k]
        mine = [(f, p) for f, p in enumerate(frame.points) if p >= 0]
        matched = self.map.match_points(
            [frame.features[f] for f, _ in mine], self.map.points_of(self.neighborhood(earlier))
        )
        pairs = [(*mine[i], q) for i, q in matched]
        source = [act_inverse(frame.pose, points[p].position) for _, p, _ in pairs]
        target = [points[q].position for _, _, q in pairs]

        def error(a: Similarity3, i: int) -> float:
            """The larger error of both directions: the earlier point in keyframe k, and
            the point of k in the first keyframe that saw the earlier one."""
            f, _, q = pairs[i]
            j = min(points[q].seen)
            other = self.map.keyframes[j]
            return max(
                self.map.error(rigid(a), target[i], frame.features[f]),
                self.map.error(other.pose, act(a, source[i]), other.features[points[q].seen[j]]),
            )

        def fit(sample: tuple[int, ...]) -> list[Similarity3]:
            return [
                align_points(
                    [source[i] for i in sample], [target[i] for i in sample], not s.stereo
                )
            ]

        found = ransac(
            len(pairs), _SAMPLE, fit, error, 2.0 * s.threshold, self.rng, s.confidence,
            s.max_trials,
        )  # fmt: skip
        if found is None or len(found.inliers) < s.min_inliers:
            return None
        located = self.map.refine(
            rigid(found.model), frame.features, [(pairs[i][0], pairs[i][2]) for i in found.inliers]
        )
        if located is None:
            return None
        kept = {f for f, _ in located.matches}
        inliers = [i for i in found.inliers if pairs[i][0] in kept]
        scale = 1.0
        if not s.stereo:
            scale = _ratio(
                [act_inverse(located.pose, target[i]) for i in inliers],
                [source[i] for i in inliers],
            )
        return Loop(
            earlier, k, Similarity3(scale, located.pose.r, located.pose.t),
            tuple((pairs[i][1], pairs[i][2]) for i in inliers),
        )  # fmt: skip

    def essential_graph(self) -> list[tuple[int, int]]:
        """The spanning tree, the pairs with many shared points and the loops so far."""
        edges = {(j, i) for i, j in enumerate(self.parents) if j >= 0}
        for i in range(len(self.map.keyframes)):
            edges |= {(j, i) for _, j in self.covisible(i, self._strong) if j < i}
        return sorted(edges | {(loop.earlier, loop.newest) for loop in self.loops})

    def _correct(self, loop: Loop) -> None:
        """Optimizes the keyframes over the essential graph. All edges keep the relative
        poses of the map except the new loop. The points and the frames follow the keyframe
        they belong to."""
        with_scale = not self.settings.stereo
        old = [from_pose(frame.pose) for frame in self.map.keyframes]
        start = list(old)
        shift = chain(loop.corrected, undo(old[loop.newest]))
        for i in self.neighborhood(loop.newest):
            if i > 0:  # keyframe 0 defines the world frame
                start[i] = chain(shift, old[i])
        ends = (loop.earlier, loop.newest)
        weight = diagonal(*[1.0] * (DOF if with_scale else DOF - 1))
        residuals = [
            relative_similarity_residual(
                i, j,
                chain(undo(old[i]), loop.corrected if (i, j) == ends else old[j]),
                weight, with_scale,
            )
            for i, j in self.essential_graph()
        ]  # fmt: skip
        variables = [similarity_variable(a, i == 0, with_scale) for i, a in enumerate(start)]
        options = Options(max_iterations=self.settings.max_iterations, step_tolerance=1e-6)
        new = [to_similarity(v) for v in optimize(variables, residuals, options).state]
        for point in self.map.points.values():
            i = min(point.seen)
            point.position = act(new[i], act(undo(old[i]), point.position))
        for i, a in enumerate(new):
            self.map.keyframes[i].pose = rigid(a)
        for t, (i, relative) in enumerate(self.frames):
            if i >= 0:
                x, y, z = relative.t
                k = new[i].s
                self.frames[t] = (i, Pose3(relative.r, (k * x, k * y, k * z)))

    def _fuse(self, loop: Loop) -> None:
        """Makes one point of the two that show the same landmark, first for the pairs that
        confirmed the loop, then for all points near the newest keyframe."""
        ids = self.map.points_of(self.neighborhood(loop.earlier))
        for p, q in loop.pairs:
            self.map.merge(p, q)
        for i in self.neighborhood(loop.newest):
            self.map.merge_similar(i, [q for q in ids if q in self.map.points])


def _ratio(target: Sequence[Vec3], source: Sequence[Vec3]) -> float:
    """The s that minimizes the sum of |target - s source|^2."""
    above, below = 0.0, 0.0
    for a, b in zip(target, source, strict=True):
        above += a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
        below += b[0] * b[0] + b[1] * b[1] + b[2] * b[2]
    return above / below
