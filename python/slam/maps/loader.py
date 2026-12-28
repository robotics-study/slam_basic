"""Map / scenario loaders. Dispatch on the yaml `type` field, not the extension.

A scenario IS an episode's input stream definition (spec/data_formats.md): the GT
waypoint polyline + step spacing, the sensor block, optional landmark points, the
odometry noise sigmas and the seed. The loader parses; core/sim builds the Step
stream from it (the loader never touches rng).
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from ..core.types import (
    Box3,
    BoxPoints,
    CameraConfig,
    ImuConfig,
    LidarConfig,
    LoopClosureConfig,
    PlaceAlias,
    Plane,
    Point,
    PointsConfig,
    Pole,
    Pose,
    SensorConfig,
    SplineConfig,
    Vec3,
    Vec6,
    WallPoints,
    WorldConfig,
)
from .occupancy_grid import OccupancyGrid2D
from .pgm import read_pgm


def load_map(path: str | Path) -> OccupancyGrid2D:
    path = Path(path)
    with open(path, encoding="utf-8") as fh:
        raw = yaml.safe_load(fh)
    map_type = raw.get("type")
    if map_type != "occupancy_grid":
        raise ValueError(f"unsupported map type {map_type!r} (only occupancy_grid)")
    image_path = (path.parent / raw["image"]).resolve()
    _, _, pixels = read_pgm(str(image_path))
    origin = raw["origin"]
    return OccupancyGrid2D(
        pixels=pixels,
        resolution=float(raw["resolution"]),
        origin=(float(origin[0]), float(origin[1])),
        free_thresh=float(raw.get("free_thresh", 0.65)),
    )


@dataclass(frozen=True)
class Scenario:
    """One parsed scenario yaml: the map, the GT polyline (world coords), the arc
    spacing, the sensor block, landmark points (id = list order; optional on EITHER
    sensor type — a beam scenario may declare GT points for scoring),
    the odometry noise sigmas and the splitmix64 seed. `loops` is the optional simulated
    loop closure front end; `camera` observes the 3D `points`. `poses3` lists one SE(3)
    body pose per step instead of a path; `waypoints` then holds their (x, y) and
    `step_meters` is infinite, since nothing is resampled. A `spline` is the third way to
    declare the motion, with `waypoints` those of its control points; `imu` needs it. The
    `lidar` needs it too, and a 3D `world` to look at."""

    map_path: str  # resolved absolute path to the map yaml
    grid: OccupancyGrid2D
    waypoints: tuple[Point, ...]
    step_meters: float
    sensor: SensorConfig
    landmarks: tuple[Point, ...] | None
    sigma_xy: float
    sigma_theta: float
    seed: int
    loops: LoopClosureConfig | None = None
    camera: CameraConfig | None = None
    points: PointsConfig | None = None
    poses3: tuple[Vec6, ...] | None = None
    spline: SplineConfig | None = None
    imu: ImuConfig | None = None
    world: WorldConfig | None = None
    lidar: LidarConfig | None = None


def _number(raw: Mapping[str, Any], key: str, default: float | None = None, *,
            low: float = -math.inf, high: float = math.inf, open_low: bool = False) -> float:
    """raw[key] as a float inside [low, high] ((low, high] when open_low)."""
    if key not in raw and default is None:
        raise ValueError(f"missing required key '{key}'")
    value = float(raw.get(key, default))
    if not (low < value if open_low else low <= value) or not value <= high:
        bracket = "(" if open_low else "["
        raise ValueError(f"'{key}' must lie in {bracket}{low}, {high}], got {value}")
    return value


def _place(raw: list[float]) -> Pose:
    """A yaml pose [x, y, theta] with theta in degrees."""
    if len(raw) != 3:
        raise ValueError(f"an alias pose is [x, y, theta_deg], got {raw}")
    return Pose(float(raw[0]), float(raw[1]), math.radians(float(raw[2])))


def _loop_closures(raw: Mapping[str, Any]) -> LoopClosureConfig:
    aliases = tuple(
        PlaceAlias(
            a=_place(alias["a"]),
            b=_place(alias["b"]),
            radius=_number(alias, "radius", low=0.0, open_low=True),
            p=_number(alias, "p", 1.0, low=0.0, high=1.0),
        )
        for alias in raw.get("aliases", [])
    )
    return LoopClosureConfig(
        radius=_number(raw, "radius", low=0.0, open_low=True),
        min_gap=int(_number(raw, "min_gap", low=1.0)),
        sigma_xy=_number(raw, "sigma_xy", low=0.0),
        sigma_theta=_number(raw, "sigma_theta", low=0.0),
        p_detect=_number(raw, "p_detect", 1.0, low=0.0, high=1.0),
        p_false=_number(raw, "p_false", 0.0, low=0.0, high=1.0),
        aliases=aliases,
    )


def _whole(raw: Mapping[str, Any], key: str, default: float | None = None) -> int:
    """raw[key] as a whole number of at least 1."""
    value = _number(raw, key, default, low=1.0)
    if value != math.floor(value):
        raise ValueError(f"'{key}' must be a whole number, got {value}")
    return int(value)


def _vec3(raw: list[float], what: str) -> Vec3:
    if len(raw) != 3:
        raise ValueError(f"{what} is [x, y, z], got {raw}")
    return float(raw[0]), float(raw[1]), float(raw[2])


def _vec6(raw: list[float], what: str) -> Vec6:
    if len(raw) != 6:
        raise ValueError(f"{what} is [x, y, z, roll, pitch, yaw] in m and deg, got {raw}")
    x, y, z, roll, pitch, yaw = (float(v) for v in raw)
    return x, y, z, roll, pitch, yaw


def _spline(raw: Mapping[str, Any]) -> SplineConfig:
    if "control" not in raw or len(raw["control"]) < 4:
        raise ValueError("a spline needs at least 4 control points")
    control = tuple(_vec6(c, "a control point") for c in raw["control"])
    knot = _number(raw, "knot", low=0.0, open_low=True)
    return SplineConfig(_number(raw, "tick", low=0.0, open_low=True), knot, control)


def _imu(raw: Mapping[str, Any]) -> ImuConfig:
    def bias(key: str) -> Vec3:
        return _vec3(raw[key], f"imu.{key}") if key in raw else (0.0, 0.0, 0.0)

    return ImuConfig(
        per_tick=_whole(raw, "per_tick"),
        sigma_gyro=_number(raw, "sigma_gyro", low=0.0),
        sigma_accel=_number(raw, "sigma_accel", low=0.0),
        sigma_gyro_walk=_number(raw, "sigma_gyro_walk", low=0.0),
        sigma_accel_walk=_number(raw, "sigma_accel_walk", low=0.0),
        gyro_bias=bias("gyro_bias"),
        accel_bias=bias("accel_bias"),
        gravity=_number(raw, "gravity", 9.81, low=0.0),
    )


def _box3(raw: Mapping[str, Any]) -> Box3:
    low, high = _vec3(raw["min"], "a box min"), _vec3(raw["max"], "a box max")
    if any(lo >= hi for lo, hi in zip(low, high, strict=True)):
        raise ValueError(f"a box of the world needs min < max, got {low} and {high}")
    return Box3(low, high)


def _plane(raw: Mapping[str, Any]) -> Plane:
    normal = _vec3(raw["normal"], "a plane normal")
    if normal == (0.0, 0.0, 0.0):
        raise ValueError("a plane normal must not be zero")
    return Plane(normal, _number(raw, "offset"))


def _pole(raw: Mapping[str, Any]) -> Pole:
    z_min = _number(raw, "z_min")
    return Pole(
        _number(raw, "x"), _number(raw, "y"), _number(raw, "radius", low=0.0, open_low=True),
        z_min, _number(raw, "z_max", low=z_min, open_low=True),
    )


def _world(raw: Mapping[str, Any]) -> WorldConfig:
    world = WorldConfig(
        planes=tuple(_plane(p) for p in raw.get("planes", [])),
        boxes=tuple(_box3(b) for b in raw.get("boxes", [])),
        poles=tuple(_pole(p) for p in raw.get("poles", [])),
    )
    if world == WorldConfig():
        raise ValueError("world needs at least one of planes, boxes, poles")
    return world


def _lidar(raw: Mapping[str, Any]) -> LidarConfig:
    elevation = [float(v) for v in raw["elevation_deg"]]
    if len(elevation) != 2 or not -90.0 <= elevation[0] <= elevation[1] <= 90.0:
        raise ValueError(f"lidar.elevation_deg is [low, high] within [-90, 90], got {elevation}")
    range_min = _number(raw, "range_min", low=0.0)
    return LidarConfig(
        rings=_whole(raw, "rings"),
        columns=_whole(raw, "columns"),
        elevation_deg=(elevation[0], elevation[1]),
        range_min=range_min,
        range_max=_number(raw, "range_max", low=range_min, open_low=True),
        sigma_range=_number(raw, "sigma_range", low=0.0),
        resolution=_number(raw, "resolution", low=0.0, open_low=True),
        mount=_vec6(raw["mount"], "lidar.mount") if "mount" in raw else (0.0,) * 6,
        every=_whole(raw, "every", 1.0),
    )


def _points(raw: Mapping[str, Any]) -> PointsConfig:
    walls = box = None
    if "walls" in raw:
        w = raw["walls"]
        z_min = _number(w, "z_min")
        walls = WallPoints(int(_number(w, "count", low=1.0)), z_min, _number(w, "z_max", low=z_min))
    if "box" in raw:
        b = raw["box"]
        low, high = _vec3(b["min"], "box.min"), _vec3(b["max"], "box.max")
        if any(lo > hi for lo, hi in zip(low, high, strict=True)):
            raise ValueError(f"box.min {low} exceeds box.max {high}")
        box = BoxPoints(int(_number(b, "count", low=1.0)), low, high)
    listed = tuple(_vec3(p, "a point") for p in raw.get("list", []))
    if not listed and walls is None and box is None:
        raise ValueError("points needs at least one of list, walls, box")
    return PointsConfig(listed, walls, box)


def _camera(raw: Mapping[str, Any]) -> CameraConfig:
    ids = raw.get("ids", "given")
    if ids not in ("given", "hidden"):
        raise ValueError(f"camera.ids must be given|hidden, got {ids!r}")
    depth_min = _number(raw, "depth_min", low=0.0, open_low=True)
    return CameraConfig(
        width=int(_number(raw, "width", low=1.0)),
        height=int(_number(raw, "height", low=1.0)),
        fx=_number(raw, "fx", low=0.0, open_low=True),
        fy=_number(raw, "fy", low=0.0, open_low=True),
        cx=_number(raw, "cx"),
        cy=_number(raw, "cy"),
        depth_min=depth_min,
        depth_max=_number(raw, "depth_max", low=depth_min),
        sigma_pixel=_number(raw, "sigma_pixel", low=0.0),
        mount=_vec6(raw["mount"], "camera.mount") if "mount" in raw else (0.0,) * 6,
        p_detect=_number(raw, "p_detect", 1.0, low=0.0, high=1.0),
        p_outlier=_number(raw, "p_outlier", 0.0, low=0.0, high=1.0),
        false_rate=_number(raw, "false_rate", 0.0, low=0.0),
        ids_given=ids == "given",
        baseline=_number(raw, "baseline", low=0.0, open_low=True) if "baseline" in raw else None,
        descriptor_flip=(
            _number(raw, "descriptor_flip", low=0.0, high=0.5) if "descriptor_flip" in raw else None
        ),
        every=_whole(raw, "every", 1.0),
    )


def _check_sensor_keys(stype: str, sensor_raw: Mapping[str, Any]) -> None:
    """Reject a setting the sensor type would silently ignore."""
    allowed = {"p_detect": ("landmarks", "detections"), "false_rate": ("detections",)}
    for key, types in allowed.items():
        if key in sensor_raw and stype not in types:
            raise ValueError(f"sensor.{key} does not apply to sensor type {stype!r}")


def load_scenario(path: str | Path) -> Scenario:
    path = Path(path)
    with open(path, encoding="utf-8") as fh:
        raw = yaml.safe_load(fh)
    timed = [key for key in ("poses3", "spline") if key in raw]
    motion = timed or ["path", "step_meters"]
    for key in ("map", *motion, "sensor", "odom_noise", "seed"):
        if key not in raw:
            raise ValueError(f"scenario {path} missing required key '{key}'")
    if timed and (len(timed) > 1 or "path" in raw or "step_meters" in raw):
        raise ValueError(f"scenario {path}: {timed[0]} replaces path and step_meters, "
                         "and only one of path, poses3, spline may be given")
    if "imu" in raw and "spline" not in raw:
        raise ValueError(f"scenario {path}: an imu needs a spline")
    if "lidar" in raw and not ("spline" in raw and "world" in raw):
        raise ValueError(f"scenario {path}: a lidar needs a spline and a world")
    if "camera" in raw and "points" not in raw:
        raise ValueError(f"scenario {path}: a camera needs points")
    grid = load_map(path.parent / raw["map"])
    poses3 = None
    if "poses3" in raw:
        poses3 = tuple(_vec6(p, "an entry of poses3") for p in raw["poses3"])
    spline = _spline(raw["spline"]) if "spline" in raw else None
    listed = poses3 or (spline.control if spline is not None else raw["path"])
    waypoints = tuple((float(p[0]), float(p[1])) for p in listed)
    sensor_raw = raw["sensor"]
    stype = sensor_raw.get("type")
    if stype not in ("beam", "landmarks", "detections"):
        raise ValueError(
            f"scenario {path} sensor.type must be beam|landmarks|detections, got {stype!r}"
        )
    _check_sensor_keys(stype, sensor_raw)
    # Optional on EITHER sensor type: a beam scenario may declare GT landmark points
    # too (the features section scores against them — the algorithm never reads them).
    landmarks: tuple[Point, ...] | None = None
    if "landmarks" in raw:
        landmarks = tuple((float(p[0]), float(p[1])) for p in raw["landmarks"])
    if stype == "detections" and (landmarks is None or "sigma_bearing" not in sensor_raw):
        raise ValueError(f"scenario {path}: detections need landmarks and sensor.sigma_bearing")
    sensor = SensorConfig(
        type=stype,
        range_max=float(sensor_raw["range_max"]),
        sigma_range=float(sensor_raw["sigma_range"]),
        beams=int(sensor_raw["beams"]) if "beams" in sensor_raw else None,
        fov_deg=float(sensor_raw["fov_deg"]) if "fov_deg" in sensor_raw else None,
        sigma_bearing=(
            float(sensor_raw["sigma_bearing"]) if "sigma_bearing" in sensor_raw else None
        ),
        p_detect=(
            _number(sensor_raw, "p_detect", low=0.0, high=1.0)
            if "p_detect" in sensor_raw else None
        ),
        false_rate=(
            _number(sensor_raw, "false_rate", low=0.0) if "false_rate" in sensor_raw else None
        ),
        every=_whole(sensor_raw, "every", 1.0),
    )
    return Scenario(
        map_path=str((path.parent / raw["map"]).resolve()),
        grid=grid,
        waypoints=waypoints,
        step_meters=math.inf if timed else float(raw["step_meters"]),
        sensor=sensor,
        landmarks=landmarks,
        sigma_xy=float(raw["odom_noise"]["sigma_xy"]),
        sigma_theta=float(raw["odom_noise"]["sigma_theta"]),
        seed=int(raw["seed"]),
        loops=_loop_closures(raw["loop_closures"]) if "loop_closures" in raw else None,
        camera=_camera(raw["camera"]) if "camera" in raw else None,
        points=_points(raw["points"]) if "points" in raw else None,
        poses3=poses3,
        spline=spline,
        imu=_imu(raw["imu"]) if "imu" in raw else None,
        world=_world(raw["world"]) if "world" in raw else None,
        lidar=_lidar(raw["lidar"]) if "lidar" in raw else None,
    )
