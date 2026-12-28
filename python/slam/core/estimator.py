"""The Estimator base — the common surface every algorithm in this repo implements.

Mirrors the C++ `core/estimator.hpp`. One abstract per-step hook (`update`) plus a
`finalize` that returns the run's EstimateResult; the concrete `run` template is
SHARED (not per-algorithm): it walks the episode's steps, echoes each input Step to
the trace as `step_observed` before the estimator sees it, then calls finalize. An
algorithm therefore never emits step_observed itself and never touches ground truth
except through what run() hands it.

An algorithm depends ONLY on these core abstractions (Step / Episode / EstimateResult
/ TraceRecorder / ParamSet) — never on a concrete map class (Episode.grid is the
ScanGrid protocol) and never on another algorithm module. `required_capabilities()`
declares which sensor type the estimator consumes; the demo asserts it matches the
scenario's sensor before running (`check_capabilities`).
"""

from __future__ import annotations

import enum
from abc import ABC, abstractmethod

from .params import ParamSet
from .trace import TraceRecorder
from .types import (
    CameraConfig,
    Episode,
    EstimateResult,
    ImuConfig,
    LidarConfig,
    LoopClosureConfig,
    SensorConfig,
    Step,
)


class Capability(enum.Enum):
    """Inputs an estimator can consume. The primary sensors match the scenario's
    `sensor.type`; the others are extra inputs a scenario may carry on top of it."""

    BEAM = "beam"  # laser beam scans (DDA raycast endpoints, robot frame)
    LANDMARKS = "landmarks"  # point landmark observations (id, bearing, range)
    DETECTIONS = "detections"  # landmark detections without id (bearing, range)
    # Extra inputs.
    LOOP_CLOSURES = "loop_closures"  # loop closure constraints
    IMU = "imu"  # angular rate and specific force samples
    LIDAR = "lidar"  # range images of a spinning multi-ring LiDAR
    CAMERA = "camera"  # image features (u, v)
    CAMERA_IDS = "camera_ids"  # ... matched to point ids
    CAMERA_STEREO = "camera_stereo"  # ... with the column in a right image
    CAMERA_DESCRIPTORS = "camera_descriptors"  # ... with binary descriptors


PRIMARY_SENSORS = frozenset({Capability.BEAM, Capability.LANDMARKS, Capability.DETECTIONS})


def provided_capabilities(
    sensor: SensorConfig,
    loops: LoopClosureConfig | None,
    camera: CameraConfig | None,
    imu: ImuConfig | None = None,
    lidar: LidarConfig | None = None,
) -> set[Capability]:
    """The inputs a scenario carries."""
    provided = {Capability(sensor.type)}
    if loops is not None:
        provided.add(Capability.LOOP_CLOSURES)
    if imu is not None:
        provided.add(Capability.IMU)
    if lidar is not None:
        provided.add(Capability.LIDAR)
    if camera is not None:
        provided.add(Capability.CAMERA)
        if camera.ids_given:
            provided.add(Capability.CAMERA_IDS)
        if camera.baseline is not None:
            provided.add(Capability.CAMERA_STEREO)
        if camera.descriptor_flip is not None:
            provided.add(Capability.CAMERA_DESCRIPTORS)
    return provided


def check_capabilities(name: str, required: set[Capability], provided: set[Capability]) -> None:
    """Raise unless a scenario providing `provided` can feed the estimator `name`.

    The primary sensor must be one of those the estimator names (naming none means it
    uses none); every extra input it names must be present. Inputs it does not name are
    ignored, so a new kind of input never affects an existing estimator."""
    primary = required & PRIMARY_SENSORS
    lacking = required - PRIMARY_SENSORS - provided
    if primary and not primary & provided:
        lacking |= primary
    if lacking:
        wants = ", ".join(sorted(c.value for c in lacking))
        has = ", ".join(sorted(c.value for c in provided))
        raise ValueError(f"{name} needs {wants}; the scenario provides {has}")


class Estimator(ABC):
    """Base for every estimator: filtering / registration / filter_based / graph_based."""

    def __init__(self, params: ParamSet) -> None:
        self.params = params
        self.episode: Episode | None = None  # set by run() before the first update

    @property
    @abstractmethod
    def name(self) -> str:
        """Algorithm id; matches the config filename and trace `algorithm` field."""
        ...

    @abstractmethod
    def required_capabilities(self) -> set[Capability]: ...

    @abstractmethod
    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        """Consume one step (odometry + observation); emit this step's estimation
        events on `recorder` (None = tracing off — zero cost on the hot path)."""
        ...

    @abstractmethod
    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        """Build the run's result; batch families emit their trajectory_found here."""
        ...

    def run(
        self, episode: Episode, recorder: TraceRecorder | None = None
    ) -> EstimateResult:
        """Shared template: echo each step, update per step, then finalize."""
        self.episode = episode
        for step in episode.steps:
            if recorder is not None:
                recorder.step_observed(step)
            self.update(step, recorder)
        return self.finalize(recorder)
