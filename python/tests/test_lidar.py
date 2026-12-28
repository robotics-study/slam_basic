"""The LiDAR: firing pattern, limits, noise, motion distortion, and what the two LiDAR
scenarios are meant to contain."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from slam.core.estimator import Capability, check_capabilities, provided_capabilities
from slam.core.lidar import Lidar, LidarSimulator
from slam.core.rng import Rng
from slam.core.se3 import act, compose
from slam.core.sim import build_episode
from slam.core.trajectory import Spline
from slam.core.types import (
    Box3,
    CameraConfig,
    Episode,
    LidarConfig,
    Plane,
    PointsConfig,
    SplineConfig,
    Vec3,
    Vec6,
    WorldConfig,
)
from slam.core.world import World
from slam.maps.loader import Scenario, load_scenario

SCENARIOS = Path(__file__).resolve().parents[2] / "maps" / "scenarios"

# A room of 10 x 8 x 3 m around the origin, and a sensor standing in its middle.
ROOM = WorldConfig(planes=(
    Plane((0.0, 0.0, 1.0), 0.0), Plane((0.0, 0.0, 1.0), 3.0),
    Plane((1.0, 0.0, 0.0), 5.0), Plane((1.0, 0.0, 0.0), -5.0),
    Plane((0.0, 1.0, 0.0), 4.0), Plane((0.0, 1.0, 0.0), -4.0),
))
STILL = SplineConfig(0.1, 1.0, ((0.0, 0.0, 1.0, 0.0, 0.0, 0.0),) * 5)
FLAT = LidarConfig(rings=1, columns=4, elevation_deg=(0.0, 0.0), range_min=0.5, range_max=20.0,
                   sigma_range=0.0, resolution=0.001)


def _scan(
    config: LidarConfig, t: int = 1, spline: SplineConfig = STILL, world: WorldConfig = ROOM
) -> tuple[int, ...]:
    scan = LidarSimulator(config, World(world), Spline(spline), seed=3).at(t)
    assert scan is not None
    return scan


def _scenario(name: str) -> Scenario:
    return load_scenario(SCENARIOS / f"{name}.yaml")


def _episode(sc: Scenario, lidar: LidarConfig | None = None) -> Episode:
    return build_episode(
        sc.grid, [], math.inf, sc.sensor, sc.landmarks, sc.sigma_xy, sc.sigma_theta, sc.seed,
        spline=sc.spline, imu=sc.imu, world=sc.world, lidar=lidar or sc.lidar,
    )


def test_columns_turn_counterclockwise_from_the_back() -> None:
    # back (-x), right (-y), front (+x), left (+y)
    assert _scan(FLAT) == (5000, 4000, 5000, 4000)
    shifted = replace(FLAT, mount=(1.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    assert _scan(shifted) == (6000, 4000, 4000, 4000)
    turned = replace(FLAT, mount=(1.0, 0.0, 0.0, 0.0, 0.0, 90.0))
    assert _scan(turned) == (4000, 4000, 4000, 6000)


def test_rings_climb_from_the_first_elevation_to_the_last() -> None:
    config = replace(FLAT, rings=3, elevation_deg=(-30.0, 30.0))
    back = _scan(config)[:3]
    # Floor 1 m below at 30 deg: 2 m. Ceiling 2 m above: 4 m.
    assert back == (2000, 5000, 4000)
    cloud = Lidar(config, 0.1).decode(_scan(config))
    assert cloud.ring.tolist() == [0, 1, 2] * 4
    assert cloud.points[0] == pytest.approx([-math.sqrt(3.0), 0.0, -1.0], abs=1e-3)
    assert cloud.points[8] == pytest.approx([2.0 * math.sqrt(3.0), 0.0, 2.0], abs=1e-3)


def test_decoded_points_shared_with_typescript() -> None:
    # document/scripts/check-engine-parity.mjs holds the same numbers.
    config = LidarConfig(2, 3, (-10.0, 20.0), 0.5, 9.0, 0.0, 0.01, every=2)
    cloud = Lidar(config, 0.1).decode((0, 100, 250, 0, 0, 333))
    assert cloud.points.tolist() == [
        [-0.9396926207859084, -1.1507915602278503e-16, 0.3420201433256687],
        [1.2310096912652597, -2.1321713298811082, -0.4341204441673258],
        [1.5645882136085387, 2.709946278893414, 1.1389270772744768],
    ]
    assert cloud.ring.tolist() == [1, 0, 1]
    assert cloud.offset.tolist() == [-0.13333333333333333, -0.06666666666666667, 0.0]


def test_the_sweep_ends_at_the_step() -> None:
    config = replace(FLAT, every=2)
    lidar = Lidar(config, 0.1)
    assert lidar.offsets == pytest.approx((-0.15, -0.1, -0.05, 0.0))
    assert lidar.offsets[-1] == 0.0
    assert lidar.decode(_scan(config, t=2)).offset == pytest.approx((-0.15, -0.1, -0.05, 0.0))
    simulator = LidarSimulator(config, World(ROOM), Spline(STILL), seed=3)
    assert [simulator.at(t) is None for t in range(5)] == [True, True, False, True, False]


def test_a_return_outside_the_limits_is_zero() -> None:
    assert _scan(replace(FLAT, range_max=4.5)) == (0, 4000, 0, 4000)
    assert _scan(replace(FLAT, range_min=4.5)) == (5000, 0, 5000, 0)
    assert _scan(FLAT, world=WorldConfig(planes=ROOM.planes[:3])) == (0, 0, 5000, 0)
    assert len(Lidar(FLAT, 0.1).decode((0, 0, 5000, 0)).points) == 1
    # Noise larger than the range never yields a negative count.
    assert min(_scan(replace(FLAT, columns=500, sigma_range=9.0))) == 0


def test_noise_has_the_declared_sigma_and_ignores_the_limits() -> None:
    config = replace(FLAT, columns=4000, sigma_range=0.02, resolution=1e-6)
    exact = np.array(_scan(replace(config, sigma_range=0.0)))
    noise = (np.array(_scan(config)) - exact) * 1e-6
    assert noise.mean() == pytest.approx(0.0, abs=0.001)
    assert noise.std() == pytest.approx(0.02, rel=0.03)
    # A ray without return consumes its draws, so the others keep their noise.
    limited = np.array(_scan(replace(config, range_max=4.5)))
    kept = limited > 0
    assert 0 < kept.sum() < 4000
    assert np.array_equal(limited[kept], np.array(_scan(config))[kept])


def test_bulk_draws_equal_single_draws() -> None:
    bulk, single = Rng(-5), Rng(-5)
    assert bulk.gaussians(1000, 0.3).tolist() == [single.gaussian(0.0, 0.3) for _ in range(1000)]
    assert bulk.gaussians(0, 0.3).tolist() == []
    assert bulk.next_u64() == single.next_u64()


def _surface_distance(world: WorldConfig, p: Vec3) -> float:
    distances = [
        abs(sum(n * v for n, v in zip(plane.normal, p, strict=True)) - plane.offset)
        for plane in world.planes
    ]
    distances += [abs(math.hypot(p[0] - c.x, p[1] - c.y) - c.radius) for c in world.poles]
    for box in world.boxes:
        out = [max(lo - v, v - hi) for lo, v, hi in zip(box.low, p, box.high, strict=True)]
        outside = math.sqrt(sum(max(v, 0.0) ** 2 for v in out))
        distances.append(outside if outside > 0.0 else -max(out))
    return min(distances)


def test_deskewing_with_the_true_motion_puts_the_points_back_on_the_surfaces() -> None:
    scenario = _scenario("hall01_lidar_loop")
    assert scenario.spline is not None and scenario.world is not None
    assert scenario.lidar is not None
    config = replace(scenario.lidar, sigma_range=0.0)
    trajectory = Spline(scenario.spline)
    lidar = Lidar(config, trajectory.tick)
    # The step in the middle of the turn on the spot.
    t = max(range(1, trajectory.steps),
            key=lambda k: abs(trajectory.state(trajectory.stamp(k)).angular_rate[2]))
    stamp = trajectory.stamp(t)
    cloud = lidar.decode(_scan(config, t, scenario.spline, scenario.world))
    raw, deskewed = [], []
    for point, offset in zip(cloud.points.tolist(), cloud.offset.tolist(), strict=True):
        at_stamp = compose(trajectory.pose(stamp), lidar.mount)
        at_firing = compose(trajectory.pose(stamp + offset), lidar.mount)
        raw.append(_surface_distance(scenario.world, act(at_stamp, point)))
        deskewed.append(_surface_distance(scenario.world, act(at_firing, point)))
    assert max(deskewed) <= config.resolution / 2 + 1e-9  # what the rounding leaves
    assert np.mean(np.array(raw) > 0.1) > 0.3


def test_a_sensor_at_rest_sees_no_distortion() -> None:
    config = replace(FLAT, columns=90, rings=4, elevation_deg=(-20.0, 20.0), sigma_range=0.02)
    simulator = LidarSimulator(replace(config, sigma_range=0.0), World(ROOM), Spline(STILL), 3)
    assert simulator.at(1) == simulator.at(2)


def test_hall_closes_a_loop_with_a_fast_turn() -> None:
    scenario = _scenario("hall01_lidar_loop")
    assert scenario.spline is not None and scenario.world is not None
    trajectory = Spline(scenario.spline)
    states = [trajectory.state(0.02 * k) for k in range(int(trajectory.duration / 0.02))]
    assert max(math.hypot(*s.angular_rate) for s in states) > math.radians(180.0)
    first = states[0].pose.t
    distances = [math.dist(first, s.pose.t) for s in states]
    assert min(distances[-100:]) < 0.5 < 7.0 < max(distances)


def test_corridor_loses_the_direction_along_it() -> None:
    scenario = _scenario("corridor04_lidar_degenerate")
    assert scenario.spline is not None
    episode = _episode(scenario)
    assert episode.lidar is not None and episode.tick is not None
    trajectory = Spline(scenario.spline)
    lidar = Lidar(episode.lidar, episode.tick)
    on_end_walls = []
    for step in episode.steps[1:]:
        assert step.stamp is not None and step.cloud is not None
        cloud = lidar.decode(step.cloud)
        xs = [
            act(compose(trajectory.pose(step.stamp + offset), lidar.mount), point)[0]
            for point, offset in zip(cloud.points[::4].tolist(), cloud.offset[::4].tolist(),
                                     strict=True)
        ]
        on_end_walls.append(sum(min(abs(x - 0.25), abs(x - 39.75)) < 0.1 for x in xs))
    # Every other surface is parallel to the corridor and says nothing about x.
    degenerate = [k for k, n in enumerate(on_end_walls) if n == 0]
    assert 80 < len(degenerate) < 120
    assert degenerate == list(range(degenerate[0], degenerate[-1] + 1))
    assert min(on_end_walls[0], on_end_walls[-1]) >= 10


def test_lidar_leaves_the_other_inputs_untouched() -> None:
    scenario = _scenario("corridor04_lidar_degenerate")
    short = replace(scenario, spline=replace(STILL, control=scenario.spline.control[:6]))  # type: ignore[union-attr]
    with_lidar = _episode(short)
    without = build_episode(
        short.grid, [], math.inf, short.sensor, short.landmarks, short.sigma_xy,
        short.sigma_theta, short.seed, spline=short.spline, imu=short.imu,
    )
    assert without.lidar is None and with_lidar.lidar == scenario.lidar
    assert [replace(s, cloud=None) for s in with_lidar.steps] == list(without.steps)
    assert with_lidar.steps[0].cloud is None


def test_a_camera_looks_past_a_low_box_of_the_world() -> None:
    scenario = _scenario("hall01_lidar_loop")
    camera = CameraConfig(640, 480, 300.0, 300.0, 320.0, 240.0, 0.1, 20.0, 0.0)
    points = PointsConfig(((8.0, 2.0, 0.5), (8.0, 2.0, 2.5)))
    low = WorldConfig(boxes=(Box3((5.0, 1.0, 0.0), (6.0, 3.0, 1.0)),))
    place: Vec6 = (3.0, 2.0, 1.0, 0.0, 0.0, 0.0)

    def seen(world: WorldConfig | None) -> list[int]:
        episode = build_episode(
            scenario.grid, [], math.inf, scenario.sensor, scenario.landmarks, 0.0, 0.0, 1,
            camera=camera, points=points, poses3=(place,), world=world,
        )
        return list(episode.steps[0].feature_ids or ())

    assert seen(None) == [0, 1]  # the grid is free here
    assert seen(low) == [1]


def test_lidar_is_an_extra_input_that_needs_a_spline_and_a_world() -> None:
    scenario = _scenario("corridor04_lidar_degenerate")
    provided = provided_capabilities(scenario.sensor, None, None, scenario.imu, scenario.lidar)
    check_capabilities("lio", {Capability.IMU, Capability.LIDAR}, provided)
    with pytest.raises(ValueError, match="lio needs lidar"):
        check_capabilities("lio", {Capability.LIDAR}, provided - {Capability.LIDAR})
    with pytest.raises(ValueError, match="needs a spline trajectory and a world"):
        build_episode(scenario.grid, [], math.inf, scenario.sensor, scenario.landmarks, 0.0, 0.0,
                      1, spline=STILL, lidar=scenario.lidar)
