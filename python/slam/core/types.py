"""Language-neutral state / result types shared by every estimator.

Mirrors the C++ ``core/types.hpp``. Pose and twist are the contract's fixed-frame
types (world pose in meters/radians, robot-frame motion command); ``Step`` is one
simulator step (ground truth + what the algorithm actually sees) and ``Episode`` is
the whole stream an estimator consumes. The wire shapes in ``core/trace.py`` mirror
these types field for field.

Coordinate frames are owned by the map layer only: world points stay floats here,
grid indices stay ``(row, col)`` ints there (``ScanGrid`` exposes both frames and the
conversion between them).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

import numpy as np

# World point (x, y) in meters — scan endpoints live in the ROBOT frame, every other
# point in this codebase is world-frame.
Point = tuple[float, float]
# Grid index (row, col), ints; row 0 = top image row. Owned by the map layer.
Cell = tuple[int, int]
# 3D point or vector (x, y, z) in meters (or radians for a rotation vector).
Vec3 = tuple[float, float, float]
# 3x3 rotation matrix, row-major.
Rotation = tuple[float, float, float, float, float, float, float, float, float]
# Pose as written in yaml: [x, y, z, roll, pitch, yaw], meters and DEGREES.
Vec6 = tuple[float, float, float, float, float, float]
# Binary descriptor: 8 words of 32 bits; bit k is bit k & 31 of word k >> 5.
Descriptor = tuple[int, ...]
DESCRIPTOR_BITS = 256


@dataclass(frozen=True)
class Pose:
    """World pose (x, y meters, theta radians in [-pi, pi) after ``wrap``)."""

    x: float
    y: float
    theta: float


@dataclass(frozen=True)
class Pose3:
    """Rigid motion T_ab in 3D: x_a = r x_b + t. Operations live in core/se3.py."""

    r: Rotation
    t: Vec3


@dataclass(frozen=True)
class Twist:
    """Robot-frame motion command: displacement (dx, dy) meters + rotation dtheta rad.

    A Step's twist is the EXACT inverse composition gt_{t-1}^-1 (+) gt_t plus drawn
    noise — see core/sim.py; algorithms never see the ground-truth pose itself.
    """

    dx: float
    dy: float
    dtheta: float


@dataclass(frozen=True)
class LandmarkObs:
    """One landmark observation: id = scenario list order, bearing relative to the
    robot heading (rad), range in meters. Association is GIVEN (as in the FastSLAM
    papers) — matching observations to landmarks is not an algorithm's problem."""

    id: int
    bearing: float
    range: float


@dataclass(frozen=True)
class Detection:
    """One landmark detection of UNKNOWN correspondence: bearing relative to the robot
    heading (rad) and range (m). It may be a false detection; the truth is kept apart in
    ``Step.detection_ids``."""

    bearing: float
    range: float


@dataclass(frozen=True)
class LoopClosure:
    """A loop closure constraint between the past step `i` and the step that carries it:
    `d` is the measured pose of the current step in the frame of step `i`."""

    i: int
    d: Twist


@dataclass(frozen=True)
class Feature:
    """One image feature at pixel (u, v). `id` is the point the front end matched it to
    (None: unmatched, or the scenario hides ids); the match may be wrong. `u_right` is the
    column in the right image of a stereo pair (None: not seen there). The truth is kept
    apart in ``Step.feature_ids``."""

    u: float
    v: float
    id: int | None = None
    u_right: float | None = None
    descriptor: Descriptor | None = None


@dataclass(frozen=True)
class ImuSample:
    """One reading of the inertial measurement unit at time `stamp` (s): angular rate
    (rad/s) and specific force (m/s^2), both in body axes."""

    stamp: float
    gyro: Vec3
    accel: Vec3


@dataclass(frozen=True)
class ImuTruth:
    """What an inertial estimator has to find besides the pose, at the stamp of its step:
    the body velocity in world axes and the two sensor biases."""

    velocity: Vec3
    gyro_bias: Vec3
    accel_bias: Vec3


@dataclass(frozen=True)
class LandmarkEstimate:
    """An estimator's current belief about landmark `id` (world position + optional
    per-axis standard deviations, emitted on landmarks_updated events)."""

    id: int
    x: float
    y: float
    sx: float | None = None
    sy: float | None = None


@dataclass(frozen=True)
class Step:
    """One simulator step t. `gt` is ground truth (visualization + metrics ONLY —
    algorithms read `odom` and the observation, never gt). `odom` is the noisy
    robot-frame command that ARRIVED at t (None on step 0: no move arrived there);
    exactly one of scan / obs / detections carries the sensor reading per the scenario's
    type, except in the steps a sensor with `every` > 1 skips, where all three are None.
    `loops` is set iff the scenario declares loop closures.

    `detection_ids` and `loop_inliers` are ground truth like `gt`: the landmark id of
    each detection (-1 = false detection) and whether each loop closure is correct.

    With a camera, `features` holds the image features; `feature_ids` (the point each one
    really shows, -1 = none) and `camera_gt` (T_world_camera) are ground truth. `gt3` is
    the true SE(3) body pose, set only when the scenario lists `poses3` or a `spline`;
    otherwise the body pose is `gt` lifted to z = 0.

    A spline scenario has time: `stamp` is that of the step in seconds. `imu` holds the
    samples taken after the previous step up to and including `stamp`; `imu_gt` is ground
    truth. `cloud` is a LiDAR scan as a range image, one integer per ray in firing order
    (0 = no return), whose sweep ended at `stamp`; core/lidar turns it into points."""

    t: int
    gt: Pose
    odom: Twist | None
    scan: tuple[Point, ...] | None
    obs: tuple[LandmarkObs, ...] | None
    detections: tuple[Detection, ...] | None = None
    detection_ids: tuple[int, ...] | None = None
    loops: tuple[LoopClosure, ...] | None = None
    loop_inliers: tuple[bool, ...] | None = None
    gt3: Pose3 | None = None
    camera_gt: Pose3 | None = None
    features: tuple[Feature, ...] | None = None
    feature_ids: tuple[int, ...] | None = None
    stamp: float | None = None
    imu: tuple[ImuSample, ...] | None = None
    imu_gt: ImuTruth | None = None
    cloud: tuple[int, ...] | None = None


@dataclass(frozen=True)
class SensorConfig:
    """Parsed `sensor:` block of a scenario yaml (see spec/data_formats.md). The
    `type` string equals the Capability value an estimator must declare."""

    type: str  # "beam" | "landmarks" | "detections"
    range_max: float
    sigma_range: float
    beams: int | None = None
    fov_deg: float | None = None
    sigma_bearing: float | None = None
    p_detect: float | None = None  # None = 1: every visible landmark is observed
    false_rate: float | None = None  # None = 0: no false detections
    every: int = 1  # measures in the steps t with t mod every == 0


@dataclass(frozen=True)
class PlaceAlias:
    """Two places that look the same: the surroundings of pose `b` are indistinguishable
    from those of pose `a`, within `radius` meters of either; `p` is the probability that
    such a visit yields a (wrong) loop closure."""

    a: Pose
    b: Pose
    radius: float
    p: float = 1.0


@dataclass(frozen=True)
class LoopClosureConfig:
    """Parsed `loop_closures:` block of a scenario yaml (see spec/data_formats.md)."""

    radius: float
    min_gap: int
    sigma_xy: float
    sigma_theta: float
    p_detect: float = 1.0
    p_false: float = 0.0
    aliases: tuple[PlaceAlias, ...] = ()


@dataclass(frozen=True)
class WallPoints:
    """`count` random points on the walls, at heights in [z_min, z_max]."""

    count: int
    z_min: float
    z_max: float


@dataclass(frozen=True)
class BoxPoints:
    """`count` random points in the axis-aligned box [low, high]."""

    count: int
    low: Vec3
    high: Vec3


@dataclass(frozen=True)
class PointsConfig:
    """Parsed `points:` block: listed points, then wall points, then box points."""

    listed: tuple[Vec3, ...] = ()
    walls: WallPoints | None = None
    box: BoxPoints | None = None


@dataclass(frozen=True)
class CameraConfig:
    """Parsed `camera:` block (see spec/data_formats.md). Pixels for the image and the
    intrinsics, meters for depth and baseline; `mount` is the camera in the body frame."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    depth_min: float
    depth_max: float
    sigma_pixel: float
    mount: Vec6 = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    p_detect: float = 1.0
    p_outlier: float = 0.0
    false_rate: float = 0.0
    ids_given: bool = True
    baseline: float | None = None  # None = one camera
    descriptor_flip: float | None = None  # None = no descriptors
    every: int = 1  # takes a frame in the steps t with t mod every == 0


@dataclass(frozen=True)
class SplineConfig:
    """Parsed `spline:` block: a uniform cubic B-spline over [x, y, z, roll, pitch, yaw].
    `tick` is the time between steps and `knot` the time between control points, in
    seconds."""

    tick: float
    knot: float
    control: tuple[Vec6, ...]


@dataclass(frozen=True)
class ImuConfig:
    """Parsed `imu:` block (see spec/data_formats.md). The noise densities are those of
    continuous time, so they do not depend on the sampling rate. The biases are those of
    the first sample."""

    per_tick: int
    sigma_gyro: float  # rad/s/sqrt(Hz)
    sigma_accel: float  # m/s^2/sqrt(Hz)
    sigma_gyro_walk: float  # rad/s^2/sqrt(Hz)
    sigma_accel_walk: float  # m/s^3/sqrt(Hz)
    gyro_bias: Vec3 = (0.0, 0.0, 0.0)
    accel_bias: Vec3 = (0.0, 0.0, 0.0)
    gravity: float = 9.81


@dataclass(frozen=True)
class Plane:
    """The infinite plane of the points p with normal . p = offset."""

    normal: Vec3
    offset: float


@dataclass(frozen=True)
class Box3:
    """The solid axis-aligned box [low, high]."""

    low: Vec3
    high: Vec3


@dataclass(frozen=True)
class Pole:
    """The side of a vertical cylinder between two heights."""

    x: float
    y: float
    radius: float
    z_min: float
    z_max: float


@dataclass(frozen=True)
class WorldConfig:
    """Parsed `world:` block: the surfaces of the 3D world."""

    planes: tuple[Plane, ...] = ()
    boxes: tuple[Box3, ...] = ()
    poles: tuple[Pole, ...] = ()


@dataclass(frozen=True)
class LidarConfig:
    """Parsed `lidar:` block (see spec/data_formats.md). `elevation_deg` holds the angles of
    the first and the last ring, `mount` is the LiDAR in the body frame, and one turn takes
    `every` steps. Ranges are reported in multiples of `resolution`."""

    rings: int
    columns: int
    elevation_deg: tuple[float, float]
    range_min: float
    range_max: float
    sigma_range: float
    resolution: float
    mount: Vec6 = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    every: int = 1


@dataclass(frozen=True)
class LogOddsGrid:
    """A log-odds occupancy map (the mapping section's output): one float per cell on
    the SAME raster geometry as the ground-truth grid it is scored against. A cell
    counts occupied iff log_odds > 0 (unknown stays at its prior, never "occupied")."""

    resolution: float
    origin: tuple[float, float]
    log_odds: np.ndarray  # [H, W] float64


@runtime_checkable
class ScanGrid(Protocol):
    """Read-only grid view the simulator raycasts against and metrics score against.
    Algorithms depend on THIS (via Episode.grid), never on a concrete map class."""

    @property
    def width(self) -> int: ...

    @property
    def height(self) -> int: ...

    @property
    def resolution(self) -> float: ...

    @property
    def origin(self) -> tuple[float, float]: ...

    def in_bounds(self, row: int, col: int) -> bool: ...

    def occupied(self, row: int, col: int) -> bool: ...

    def free_mask(self) -> np.ndarray:
        """Boolean [H, W] mask of free cells (read-only view; viz + metrics read it)."""
        ...

    def cell_to_world(self, row: int, col: int) -> Point: ...

    def world_to_cell(self, x: float, y: float) -> Cell: ...


@dataclass(frozen=True)
class StartState:
    """Body pose, velocity (world axes) and angular rate (body axes) at step 0, which estimators
    may assume known."""

    pose: Pose3
    velocity: Vec3
    angular_rate: Vec3 = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Episode:
    """Everything one estimator run consumes: the step stream (ground truth +
    noisy odometry + observations, drawn in contract order from the scenario seed),
    the ground-truth landmark points (id = list order; optional on EITHER sensor type
    — a beam scenario may declare them too), and the ground-truth grid. `points` are the
    true 3D points (index = id) and `descriptors` their error-free descriptors. The grid,
    the landmarks and the points are the map an algorithm that localizes in a known map
    receives, ground truth for all others.

    `start` (spline scenarios) and `body_camera` (T_body_camera, camera scenarios) are
    known to algorithms: the assumed start state and a calibration. So are `tick`, the time
    between the steps of a spline scenario, and `lidar`, the data sheet of the LiDAR."""

    steps: tuple[Step, ...]
    landmarks: tuple[Point, ...] | None
    grid: ScanGrid
    points: tuple[Vec3, ...] | None = None
    descriptors: tuple[Descriptor, ...] | None = None
    start: StartState | None = None
    body_camera: Pose3 | None = None
    tick: float | None = None
    lidar: LidarConfig | None = None


@dataclass(frozen=True)
class EstimateResult:
    """What an estimator returns. `poses` is the per-step estimated pose sequence
    (index == step t). `landmarks` / `grid` are set only by sections that estimate
    them; metrics skip the matching metric when absent."""

    poses: tuple[Pose, ...]
    landmarks: tuple[LandmarkEstimate, ...] | None = None
    grid: LogOddsGrid | None = None
