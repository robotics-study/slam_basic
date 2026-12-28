"""Feature-based visual odometry with keyframes.

Every frame is located against the points that the latest keyframes see, with P3P inside
RANSAC (the 3D-to-2D scheme of Nister, Naroditsky & Bergen, CVPR 2004). When too few of
these points are still visible, the frame becomes a keyframe, new points are added, and a
bundle adjustment refines the latest keyframes (Scaramuzza & Fraundorfer, IEEE Robotics &
Automation Magazine 18(4), 2011, survey such systems). Places seen earlier are not
recognized, so the error keeps growing.

`camera_mode` = stereo reads the column in the right image, which gives the depth of a point
from one frame. `monocular` starts from two frames whose distance the images do not
determine: `first_translation` sets it, and 0 takes it from the wheel odometry between the
two frames. C++ mirror: slam/visual_slam/visual_odometry.hpp.
"""

from __future__ import annotations

from ..core.params import ParamSet
from ..core.trace import TraceRecorder
from ..core.types import Feature, Pose3
from .feature_map import Located
from .front_end import VisualEstimator


class VisualOdometry(VisualEstimator):
    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._window = params.get_int("window")

    @property
    def name(self) -> str:
        return "visual_odometry"

    def _latest(self) -> list[int]:
        n = len(self.map.keyframes)
        return list(range(max(0, n - self._window), n))

    def _track(self, features: tuple[Feature, ...], predicted: Pose3) -> Located | None:
        return self.map.locate(features, self.map.points_of(self._latest()), self.rng)

    def _grow(self, k: int, recorder: TraceRecorder | None) -> None:
        self.map.associate(k, self.map.points_of([o for o in self._latest() if o != k]))
        if self.settings.stereo:
            self.map.add_stereo_points(k)
        for other in self._latest():
            if other != k:
                self.map.triangulate_pair(other, k)
        self.map.adjust(self._latest())
