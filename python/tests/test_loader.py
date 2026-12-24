"""Scenario / map loaders against the real repo yaml files."""

import math

from conftest import REPO_ROOT

from slam.core.sim import landmark_visible, resample
from slam.maps.loader import load_map, load_scenario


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
        poses = resample(list(sc.waypoints), sc.step_meters)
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
        for x, y in ((p.x, p.y) for p in resample(list(sc.waypoints), 0.05)):
            clearance = min(
                math.hypot(max(abs(x - wx) - half, 0.0), max(abs(y - wy) - half, 0.0))
                for wx, wy in walls
            )
            assert clearance >= robot_radius, f"{path.name}: {clearance:.3f} m at ({x}, {y})"
