"""Ray casting against planes, boxes and poles, checked against values worked out by hand."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from slam.core.sim import raycast
from slam.core.trajectory import Spline
from slam.core.types import Box3, Plane, Pole, Vec3, WorldConfig
from slam.core.world import World
from slam.maps.loader import load_scenario

SCENARIOS = Path(__file__).resolve().parents[2] / "maps" / "scenarios"

BOX = Box3((2.0, -1.0, 0.0), (3.0, 1.0, 1.0))
POLE = Pole(4.0, 0.0, 0.5, 0.0, 2.0)


def _cast(world: WorldConfig, origin: Vec3, direction: Vec3) -> float:
    norm = math.sqrt(sum(v * v for v in direction))
    unit = np.array([[v / norm for v in direction]])
    return float(World(world).cast(np.array([origin]), unit)[0])


@pytest.mark.parametrize(
    ("origin", "direction", "expected"),
    [
        ((0.0, 0.0, 1.0), (0.0, 0.0, -1.0), 1.0),
        ((0.0, 0.0, 1.0), (3.0, 0.0, -4.0), 1.25),  # 3-4-5 triangle: 1 / (4/5)
        ((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), math.inf),  # parallel
        ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), math.inf),  # inside the plane
        ((0.0, 0.0, 1.0), (0.0, 0.0, 1.0), math.inf),  # behind the origin
        ((0.0, 0.0, -2.0), (0.0, 0.0, 1.0), 2.0),  # from below
    ],
)
def test_plane(origin: Vec3, direction: Vec3, expected: float) -> None:
    for scale in (1.0, -4.0):  # neither the length nor the sign of the normal matters
        plane = Plane((0.0, 0.0, scale), 0.0)
        assert _cast(WorldConfig(planes=(plane,)), origin, direction) == pytest.approx(expected)


@pytest.mark.parametrize(
    ("origin", "direction", "expected"),
    [
        ((0.0, 0.0, 0.5), (1.0, 0.0, 0.0), 2.0),
        ((5.0, 0.0, 0.5), (-1.0, 0.0, 0.0), 2.0),
        ((0.0, 0.0, 0.5), (0.0, 1.0, 0.0), math.inf),  # parallel to a face, outside the slab
        ((2.5, 0.0, 3.0), (0.0, 0.0, -1.0), 2.0),  # onto the top
        ((0.0, 0.0, 1.5), (4.0, 0.0, -1.0), math.sqrt(17.0) / 2.0),  # falls onto the edge
        ((0.0, 0.0, 1.5), (1.0, 0.0, 0.0), math.inf),  # over it
        ((0.0, 0.0, 0.5), (1.0, 1.0, 0.0), math.inf),  # past it
        ((0.0, 0.0, 0.5), (-1.0, 0.0, 0.0), math.inf),  # away from it
        ((2.5, 0.0, 0.5), (1.0, 0.0, 0.0), math.inf),  # from inside
        ((0.0, 1.0, 0.5), (1.0, 0.0, 0.0), 2.0),  # along the closed face
    ],
)
def test_box(origin: Vec3, direction: Vec3, expected: float) -> None:
    assert _cast(WorldConfig(boxes=(BOX,)), origin, direction) == pytest.approx(expected)


@pytest.mark.parametrize(
    ("origin", "direction", "expected"),
    [
        ((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), 3.5),
        ((0.0, 0.3, 1.0), (1.0, 0.0, 0.0), 3.6),  # 0.3-0.4-0.5 triangle
        ((0.0, 0.6, 1.0), (1.0, 0.0, 0.0), math.inf),
        ((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), math.inf),
        ((0.0, 0.0, 1.0), (7.0, 0.0, 1.0), math.sqrt(50.0) / 2.0),  # meets it at z = 1.5
        ((0.0, 0.0, 1.0), (3.0, 0.0, 1.0), math.inf),  # above the top
        ((4.0, 0.0, 5.0), (0.0, 0.0, -1.0), math.inf),  # along the axis: no caps
    ],
)
def test_pole(origin: Vec3, direction: Vec3, expected: float) -> None:
    assert _cast(WorldConfig(poles=(POLE,)), origin, direction) == pytest.approx(expected)


def test_the_nearest_surface_wins_in_any_order() -> None:
    wall = Plane((1.0, 0.0, 0.0), 6.0)
    both = WorldConfig(planes=(wall,), boxes=(BOX,), poles=(POLE,))
    assert _cast(both, (0.0, 0.0, 0.5), (1.0, 0.0, 0.0)) == 2.0
    assert _cast(both, (0.0, 0.0, 1.5), (1.0, 0.0, 0.0)) == 3.5  # over the box
    assert _cast(both, (0.0, 0.0, 2.5), (1.0, 0.0, 0.0)) == 6.0  # over the pole too


def test_blocked_only_by_what_lies_between() -> None:
    world = World(WorldConfig(boxes=(BOX,)))
    assert world.blocked((0.0, 0.0, 0.5), (4.0, 0.0, 0.5))
    assert not world.blocked((0.0, 0.0, 0.5), (1.9, 0.0, 0.5))
    assert not world.blocked((0.0, 0.0, 1.5), (4.0, 0.0, 1.5))


@pytest.mark.parametrize("name", ["hall01_lidar_loop", "corridor04_lidar_degenerate"])
def test_the_world_of_a_scenario_stands_on_its_grid(name: str) -> None:
    # The planar sensors see the grid and the LiDAR sees the world: near the floor, where
    # every box still stands, both must describe the same place. Poles are not in the grid.
    scenario = load_scenario(SCENARIOS / f"{name}.yaml")
    assert scenario.world is not None and scenario.spline is not None
    world = replace(scenario.world, poles=())
    trajectory = Spline(scenario.spline)
    for t in range(0, trajectory.steps, 15):
        x, y, _ = trajectory.pose(trajectory.stamp(t)).t
        for k in range(24):
            phi = -math.pi + (k + 0.37) * math.pi / 12.0
            seen = raycast(scenario.grid, x, y, phi, 100.0)
            assert seen == pytest.approx(
                _cast(world, (x, y, 0.3), (math.cos(phi), math.sin(phi), 0.0)), abs=1e-9
            )
