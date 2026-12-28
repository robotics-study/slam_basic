"""What every estimator of this section does with a frame, whatever map it keeps.

A stereo camera starts at once. A single camera waits for a second frame with enough
parallax. From then on each frame is tracked and becomes a keyframe when too few of the
points of the last keyframe are still seen. The pose of a frame is stored relative to its
reference keyframe, so a later correction of the keyframes also corrects the frames between
them (Mur-Artal, Montiel & Tardos, T-RO 31(5), 2015). C++ mirror: slam/visual_slam/front_end.hpp.
"""

from __future__ import annotations

import math
from abc import abstractmethod

from ..core.estimator import Capability, Estimator
from ..core.geometry import pose_compose
from ..core.params import ParamSet
from ..core.rng import Rng
from ..core.se3 import IDENTITY, act, compose, inverse, lift, planar_pose
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, Feature, Pose, Pose3, Step
from .feature_map import FeatureMap, Located, Settings


class VisualEstimator(Estimator):
    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self.settings = Settings.of(params)
        self._keyframe_ratio = params.get_float("keyframe_ratio")
        self._first_translation = params.get_float("first_translation")
        self._start = Pose(
            params.get_float("x0"), params.get_float("y0"),
            math.radians(params.get_float("theta_deg")),
        )  # fmt: skip

    def required_capabilities(self) -> set[Capability]:
        needed = {Capability.CAMERA, Capability.CAMERA_DESCRIPTORS}
        return needed | {Capability.CAMERA_STEREO} if self.settings.stereo else needed

    # --- what an estimator adds ---

    @abstractmethod
    def _track(self, features: tuple[Feature, ...], predicted: Pose3) -> Located | None:
        """Pose of a frame and its matches with the map, None when it is lost."""
        ...

    @abstractmethod
    def _grow(self, k: int, recorder: TraceRecorder | None) -> None:
        """Extends and corrects the map after keyframe k was inserted."""
        ...

    # --- the common part ---

    def _begin(self) -> None:
        assert self.episode is not None
        body_camera = self.episode.body_camera
        if body_camera is None:
            raise ValueError(f"{self.name} needs a camera")
        self._body_camera = body_camera
        self.map = FeatureMap(self.settings)
        self.rng = Rng(self.params.get_int("seed"))
        self._last = compose(lift(self._start), body_camera)
        self._motion = Pose3(IDENTITY, (0.0, 0.0, 0.0))  # from the previous frame to this
        # Per step: reference keyframe (-1 before the map exists) and pose relative to it.
        self.frames: list[tuple[int, Pose3]] = []
        self.lost: list[int] = []
        self._waiting: list[tuple[int, tuple[Feature, ...]]] = []
        self._odometry = Pose(0.0, 0.0, 0.0)  # since the first waiting frame

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        if step.t == 0:
            self._begin()
        if step.features is None:
            raise ValueError(f"{self.name} needs image features in every step")
        inserted = False
        if self.map.keyframes:
            inserted = self._follow(step.t, step.features, recorder)
        elif self.settings.stereo:
            self.map.add_keyframe(step.t, self._last, step.features, [])
            self.map.add_stereo_points(0)
            self._remember(step.t, 0, self._last)
            inserted = True
        else:
            inserted = self._wait(step, step.features)
        if recorder is not None:
            recorder.pose_estimated(step.t, self._body(self._last))
            recorder.pose3_estimated(step.t, self._last)
            if inserted:
                recorder.points_updated(
                    step.t, {i: p.position for i, p in self.map.points.items()}
                )

    def _follow(
        self, t: int, features: tuple[Feature, ...], recorder: TraceRecorder | None
    ) -> bool:
        """Tracks a frame against the map. Returns whether it became a keyframe."""
        predicted = compose(self._last, self._motion)
        found = self._track(features, predicted)
        reference = len(self.map.keyframes) - 1
        if found is None:
            self.lost.append(t)
            found = Located(predicted, ())
            # One camera cannot extend a map that it does not see, a stereo pair can.
            insert = self.settings.stereo
        else:
            known = sum(p >= 0 for p in self.map.keyframes[reference].points)
            insert = len(found.matches) < self._keyframe_ratio * known
        pose = found.pose
        if insert:
            reference = self.map.add_keyframe(t, pose, features, found.matches)
            self._grow(reference, recorder)
            pose = self.map.keyframes[reference].pose
        before = self._pose_of(len(self.frames) - 1)
        self._remember(t, reference, pose)
        # Only two tracked frames measure a motion. Taking it from predicted poses would also
        # feed the rounding errors of the rotation back into it, and they grow exponentially.
        if not self.lost or self.lost[-1] < t - 1:
            self._motion = compose(inverse(before), pose)
        return insert

    def _wait(self, step: Step, features: tuple[Feature, ...]) -> bool:
        """The start with a single camera. Returns whether the map now exists."""
        if step.odom is not None:
            self._odometry = pose_compose(self._odometry, step.odom)
        self._waiting.append((step.t, features))
        origin = self._last
        self.frames.append((-1, origin))
        if len(self._waiting) < 2 or not self.map.start_from(
            self._waiting, origin, self._length(), self.rng
        ):
            return False
        for k, (t, _) in enumerate(self._waiting):
            self._set_frame(t, k, self.map.keyframes[k].pose)
        self._last = self._pose_of(step.t)
        self._motion = compose(inverse(self._pose_of(step.t - 1)), self._last)
        return True

    def _length(self) -> float:
        """Distance assigned to the first translation of a single camera."""
        if self._first_translation > 0.0:
            return self._first_translation
        a = self._body_camera.t
        b = act(lift(self._odometry), a)
        return math.sqrt(
            (b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1])
            + (b[2] - a[2]) * (b[2] - a[2])
        )

    def _set_frame(self, t: int, k: int, pose: Pose3) -> None:
        self.frames[t] = (k, compose(inverse(self.map.keyframes[k].pose), pose))

    def _remember(self, t: int, k: int, pose: Pose3) -> None:
        self.frames.append((k, pose))
        self._set_frame(t, k, pose)
        self._last = pose

    def _pose_of(self, t: int) -> Pose3:
        k, relative = self.frames[t]
        return relative if k < 0 else compose(self.map.keyframes[k].pose, relative)

    def _body(self, camera: Pose3) -> Pose:
        return planar_pose(compose(camera, inverse(self._body_camera)))

    def camera_poses(self) -> list[Pose3]:
        """The camera pose of every step with the latest keyframe poses."""
        return [self._pose_of(t) for t in range(len(self.frames))]

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        poses = [self._body(p) for p in self.camera_poses()]
        if recorder is not None:
            recorder.trajectory_found(poses)
        return EstimateResult(poses=tuple(poses))
