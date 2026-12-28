"""Scenario / map loaders against the real repo yaml files."""

import math
from pathlib import Path
from typing import Any

import pytest
import yaml
from conftest import REPO_ROOT, SCENARIO_DIR

from slam.core.sim import landmark_visible, resample
from slam.core.trajectory import Spline
from slam.core.types import Pose
from slam.maps.loader import Scenario, load_map, load_scenario


def _path(sc: Scenario, step_meters: float, step_seconds: float) -> list[Pose]:
    """The robot's poses at an even spacing: in time for a spline, along the path otherwise."""
    if sc.spline is None:
        return resample(list(sc.waypoints), step_meters)
    spline = Spline(sc.spline)
    count = int(spline.duration / step_seconds)
    return [spline.planar_pose(k * step_seconds) for k in range(count + 1)]


def test_load_real_grid() -> None:
    g = load_map(REPO_ROOT / "maps" / "grid" / "corridor01.yaml")
    assert (g.height, g.width) == (7, 25)
    assert g.resolution == 0.5
    assert g.origin == (0.0, 0.0)
    # Border walls are occupied, corridor center is free.
    assert g.occupied(0, 0) and not g.occupied(3, 1)


def test_load_beam_scenario() -> None:
    sc = load_scenario(REPO_ROOT / "maps" / "scenarios" / "corridor01_back_and_forth.yaml")
    assert sc.sensor.type == "beam"
    assert sc.sensor.beams == 361 and sc.sensor.fov_deg == 360.0
    assert sc.sensor.sigma_bearing is None
    assert sc.landmarks is None
    # Lattice-matched odometry: sub-quantum position noise, ZERO heading noise (the
    # histogram lattice cannot represent a rotation finer than its own bin).
    assert sc.sigma_xy == 0.05 and sc.sigma_theta == 0.0
    assert sc.step_meters == 0.5
    assert sc.seed == 42
    assert len(sc.waypoints) == 3


def test_load_landmarks_scenario() -> None:
    sc = load_scenario(REPO_ROOT / "maps" / "scenarios" / "office01_landmarks.yaml")
    assert sc.sensor.type == "landmarks"
    assert sc.sensor.beams is None and sc.sensor.fov_deg is None
    assert sc.sensor.sigma_bearing == 0.03
    assert sc.landmarks is not None and len(sc.landmarks) == 10


def test_every_scenario_landmark_is_observed_along_the_path() -> None:
    # A landmark placed inside an occupied cell loads fine but is never visible.
    checked = 0
    for path in sorted((REPO_ROOT / "maps" / "scenarios").glob("*.yaml")):
        sc = load_scenario(path)
        if sc.landmarks is None or sc.sensor.type != "landmarks":
            continue
        poses = _path(sc, sc.step_meters, sc.sensor.every * 0.1)
        for lm in sc.landmarks:
            assert any(
                math.hypot(lm[0] - p.x, lm[1] - p.y) <= sc.sensor.range_max
                and landmark_visible(sc.grid, (p.x, p.y), lm)
                for p in poses
            ), f"{path.name}: landmark {lm} is never visible"
        checked += 1
    assert checked >= 2


def test_no_scenario_drives_the_robot_into_a_wall() -> None:
    # The simulator teleports along the polyline, so nothing else would notice a bad path.
    robot_radius = 0.16
    for path in sorted((REPO_ROOT / "maps" / "scenarios").glob("*.yaml")):
        sc = load_scenario(path)
        half = sc.grid.resolution / 2
        walls = [
            sc.grid.cell_to_world(r, c)
            for r in range(sc.grid.height)
            for c in range(sc.grid.width)
            if sc.grid.occupied(r, c)
        ]
        for x, y in ((p.x, p.y) for p in _path(sc, 0.05, 0.05)):
            clearance = min(
                math.hypot(max(abs(x - wx) - half, 0.0), max(abs(y - wy) - half, 0.0))
                for wx, wy in walls
            )
            assert clearance >= robot_radius, f"{path.name}: {clearance:.3f} m at ({x}, {y})"


def test_load_detections_and_loop_closures() -> None:
    sc = load_scenario(SCENARIO_DIR / "loop01_ambiguous_places.yaml")
    assert sc.sensor.type == "detections"
    assert sc.sensor.p_detect == 0.95 and sc.sensor.false_rate == 0.3
    assert sc.loops is not None
    assert (sc.loops.radius, sc.loops.min_gap) == (0.75, 20)
    assert (sc.loops.p_detect, sc.loops.p_false) == (0.5, 0.0)  # p_false: declared default
    (alias,) = sc.loops.aliases
    assert (alias.a.theta, alias.b.theta) == (math.pi / 2, -math.pi / 2)
    assert (alias.radius, alias.p) == (1.5, 0.6)
    # Neither block exists in an older scenario.
    old = load_scenario(SCENARIO_DIR / "office01_landmarks.yaml")
    assert old.loops is None and old.sensor.p_detect is None and old.sensor.false_rate is None


@pytest.mark.parametrize(
    ("block", "key", "value", "message"),
    [
        ("sensor", "p_detect", 1.2, "'p_detect' must lie in"),
        ("sensor", "false_rate", -0.1, "'false_rate' must lie in"),
        ("sensor", "type", "sonar", "sensor.type must be"),
        ("sensor", "type", "landmarks", "sensor.false_rate does not apply"),
        ("sensor", "type", "beam", "sensor.p_detect does not apply"),
        ("sensor", "sigma_bearing", None, "detections need"),
        ("loop_closures", "radius", 0.0, "'radius' must lie in"),
        ("loop_closures", "radius", None, "missing required key 'radius'"),
        ("loop_closures", "min_gap", 0, "'min_gap' must lie in"),
        ("loop_closures", "sigma_xy", -1.0, "'sigma_xy' must lie in"),
        ("loop_closures", "p_false", 2.0, "'p_false' must lie in"),
        ("loop_closures", "aliases", [{"a": [0, 0], "b": [0, 0, 0], "radius": 1}], "alias pose"),
    ],
)
def test_invalid_scenarios_are_rejected(
    tmp_path: Path, block: str, key: str, value: Any, message: str
) -> None:
    """None removes the key; anything else replaces its value."""
    raw = yaml.safe_load((SCENARIO_DIR / "loop01_ambiguous_places.yaml").read_text("utf-8"))
    raw["map"] = str(REPO_ROOT / "maps" / "grid" / "loop01.yaml")
    if value is None:
        del raw[block][key]
    else:
        raw[block][key] = value
    path = tmp_path / "bad.yaml"
    path.write_text(yaml.safe_dump(raw), encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        load_scenario(path)


def test_missing_top_level_key_and_map_type(tmp_path: Path) -> None:
    path = tmp_path / "bad.yaml"
    path.write_text("map: x\n", encoding="utf-8")
    with pytest.raises(ValueError, match="missing required key 'path'"):
        load_scenario(path)
    path.write_text("type: mesh\n", encoding="utf-8")
    with pytest.raises(ValueError, match="unsupported map type"):
        load_map(path)


def test_load_camera_points_and_listed_poses() -> None:
    sc = load_scenario(SCENARIO_DIR / "room03_unmatched_views.yaml")
    assert sc.camera is not None and sc.points is not None and sc.poses3 is not None
    assert (sc.camera.width, sc.camera.fx, sc.camera.depth_max) == (640, 420.0, 7.0)
    assert sc.camera.mount == (0.0, 0.0, 0.8, 0.0, 0.0, 0.0)
    assert (sc.camera.p_outlier, sc.camera.ids_given) == (0.0, False)
    assert (sc.camera.baseline, sc.camera.descriptor_flip) == (None, 0.05)
    assert sc.points.listed == () and sc.points.walls is not None and sc.points.box is not None
    assert (sc.points.walls.count, sc.points.box.low) == (300, (0.6, 3.6, 0.2))
    assert sc.poses3[1] == (2.8, 1.52, 0.03, 1.0, -2.0, 84.0)
    assert sc.waypoints == ((2.6, 1.5), (2.8, 1.52)) and sc.step_meters == math.inf


@pytest.mark.parametrize(
    ("block", "key", "value", "message"),
    [
        ("camera", "width", 0, "'width' must lie in"),
        ("camera", "fx", 0.0, "'fx' must lie in"),
        ("camera", "depth_min", 0.0, "'depth_min' must lie in"),
        ("camera", "depth_max", 0.1, "'depth_max' must lie in"),
        ("camera", "sigma_pixel", None, "missing required key 'sigma_pixel'"),
        ("camera", "p_outlier", 1.5, "'p_outlier' must lie in"),
        ("camera", "baseline", 0.0, "'baseline' must lie in"),
        ("camera", "descriptor_flip", 0.6, "'descriptor_flip' must lie in"),
        ("camera", "ids", "maybe", "camera.ids must be given|hidden"),
        ("camera", "mount", [0, 0, 0], "camera.mount is"),
        ("points", "list", [[1.0, 2.0]], "a point is"),
        ("points", "walls", {"count": 0, "z_min": 0, "z_max": 1}, "'count' must lie in"),
        ("points", "walls", {"count": 1, "z_min": 2, "z_max": 1}, "'z_max' must lie in"),
        ("points", "box", {"count": 1, "min": [0, 2, 0], "max": [1, 1, 1]}, "exceeds box.max"),
        (None, "points", {}, "at least one of list, walls, box"),
        (None, "points", None, "a camera needs points"),
        (None, "path", [[1.5, 1.5], [2.5, 1.5]], "poses3 replaces path"),
        (None, "poses3", [[1.5, 1.5, 0.0]], "an entry of poses3 is"),
    ],
)
def test_invalid_camera_scenarios_are_rejected(
    tmp_path: Path, block: str | None, key: str, value: Any, message: str
) -> None:
    raw = yaml.safe_load((SCENARIO_DIR / "room03_unmatched_views.yaml").read_text("utf-8"))
    raw["map"] = str(REPO_ROOT / "maps" / "grid" / "room03.yaml")
    target = raw if block is None else raw[block]
    if value is None:
        del target[key]
    else:
        target[key] = value
    path = tmp_path / "bad.yaml"
    path.write_text(yaml.safe_dump(raw), encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        load_scenario(path)


def _reject(
    tmp_path: Path, scenario: str, block: str | None, key: str, value: Any, message: str
) -> None:
    """Break one setting of a scenario that loads: None removes the key."""
    raw = yaml.safe_load((SCENARIO_DIR / f"{scenario}.yaml").read_text("utf-8"))
    raw["map"] = str((SCENARIO_DIR / raw["map"]).resolve())
    target = raw if block is None else raw[block]
    if value is None:
        del target[key]
    else:
        target[key] = value
    path = tmp_path / "bad.yaml"
    path.write_text(yaml.safe_dump(raw), encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        load_scenario(path)


def test_load_spline_and_imu() -> None:
    sc = load_scenario(SCENARIO_DIR / "room03_imu_walk.yaml")
    assert sc.spline is not None and sc.imu is not None and sc.poses3 is None
    assert (sc.spline.tick, sc.spline.knot, len(sc.spline.control)) == (0.1, 0.5, 63)
    assert sc.step_meters == math.inf
    assert sc.waypoints[7] == sc.spline.control[7][:2]
    assert (sc.imu.per_tick, sc.imu.sigma_accel, sc.imu.gravity) == (20, 0.02, 9.81)
    assert sc.imu.gyro_bias == (0.01, -0.008, 0.005)
    assert sc.sensor.every == 10
    camera = load_scenario(SCENARIO_DIR / "room03_camera_imu.yaml").camera
    assert camera is not None and camera.every == 2


@pytest.mark.parametrize(
    ("block", "key", "value", "message"),
    [
        ("spline", "control", [[0, 0, 0, 0, 0, 0]] * 3, "at least 4 control points"),
        ("spline", "control", None, "at least 4 control points"),
        ("spline", "control", [[0, 0, 0]] * 4, "a control point is"),
        ("spline", "tick", 0.0, "'tick' must lie in"),
        ("spline", "knot", None, "missing required key 'knot'"),
        ("imu", "per_tick", 0, "'per_tick' must lie in"),
        ("imu", "per_tick", 2.5, "'per_tick' must be a whole number"),
        ("imu", "sigma_gyro", -0.1, "'sigma_gyro' must lie in"),
        ("imu", "sigma_accel_walk", None, "missing required key 'sigma_accel_walk'"),
        ("imu", "accel_bias", [0.0, 1.0], "imu.accel_bias is"),
        ("imu", "gravity", -9.81, "'gravity' must lie in"),
        ("sensor", "every", 0, "'every' must lie in"),
        ("sensor", "every", 1.5, "'every' must be a whole number"),
        (None, "path", [[1.0, 1.0], [2.0, 1.0]], "spline replaces path"),
        (None, "poses3", [[1.0, 1.0, 0.0, 0.0, 0.0, 0.0]], "only one of path, poses3, spline"),
    ],
)
def test_invalid_imu_scenarios_are_rejected(
    tmp_path: Path, block: str | None, key: str, value: Any, message: str
) -> None:
    _reject(tmp_path, "room03_imu_walk", block, key, value, message)


def test_an_imu_needs_a_spline(tmp_path: Path) -> None:
    imu = {"per_tick": 1, "sigma_gyro": 0, "sigma_accel": 0, "sigma_gyro_walk": 0,
           "sigma_accel_walk": 0}
    _reject(tmp_path, "office01_landmarks", None, "imu", imu, "an imu needs a spline")


def test_load_world_and_lidar() -> None:
    sc = load_scenario(SCENARIO_DIR / "hall01_lidar_loop.yaml")
    assert sc.world is not None and sc.lidar is not None
    assert (len(sc.world.planes), len(sc.world.boxes), len(sc.world.poles)) == (6, 5, 5)
    assert sc.world.planes[1].normal == (0.0, 0.0, 1.0) and sc.world.planes[1].offset == 3.0
    assert sc.world.boxes[0].high == (10.0, 7.5, 3.0)
    assert (sc.world.poles[0].x, sc.world.poles[0].radius) == (1.25, 0.1)
    assert (sc.lidar.rings, sc.lidar.columns, sc.lidar.every) == (16, 180, 1)
    assert sc.lidar.elevation_deg == (-15.0, 15.0)
    assert sc.lidar.mount == (0.05, 0.0, 0.1, 0.0, 0.0, 0.0)


_POLE = {"x": 1, "y": 1, "radius": 0.1, "z_min": 0, "z_max": 1}


@pytest.mark.parametrize(
    ("block", "key", "value", "message"),
    [
        ("lidar", "rings", 0, "'rings' must lie in"),
        ("lidar", "columns", 1.5, "'columns' must be a whole number"),
        ("lidar", "elevation_deg", [15, -15], "elevation_deg is"),
        ("lidar", "elevation_deg", [-15, 0, 15], "elevation_deg is"),
        ("lidar", "elevation_deg", [-91, 0], "elevation_deg is"),
        ("lidar", "range_max", 0.5, "'range_max' must lie in"),
        ("lidar", "sigma_range", -0.1, "'sigma_range' must lie in"),
        ("lidar", "resolution", 0.0, "'resolution' must lie in"),
        ("lidar", "mount", [0, 0, 1], "lidar.mount is"),
        ("lidar", "every", 0, "'every' must lie in"),
        ("world", "planes", [{"normal": [0, 0, 0], "offset": 1}], "must not be zero"),
        ("world", "boxes", [{"min": [0, 0, 0], "max": [1, 0, 1]}], "needs min < max"),
        ("world", "poles", [{**_POLE, "radius": 0}], "'radius' must lie in"),
        ("world", "poles", [{**_POLE, "z_max": 0}], "'z_max' must lie in"),
        (None, "world", {}, "at least one of planes, boxes, poles"),
        (None, "world", None, "a lidar needs a spline and a world"),
    ],
)
def test_invalid_lidar_scenarios_are_rejected(
    tmp_path: Path, block: str | None, key: str, value: Any, message: str
) -> None:
    _reject(tmp_path, "hall01_lidar_loop", block, key, value, message)
