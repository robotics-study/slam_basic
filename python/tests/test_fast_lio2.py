"""lidar_odometry.fast_lio2: the region of the map, accuracy, the noise-free limit, and values
pinned to the C++ mirror."""

import io
import json
import math
from dataclasses import replace

import pytest
from conftest import SCENARIO_DIR, config

from slam.core.estimator import Capability
from slam.core.metrics import evaluate
from slam.core.params import ParamError, ParamSet
from slam.core.trace import TraceRecorder
from slam.core.types import Episode
from slam.demos.demo_common import episode_of
from slam.lidar_odometry.fast_lio2 import FastLio2, MapRegion
from slam.maps.loader import Scenario, load_scenario


def _params() -> ParamSet:
    return ParamSet.from_yaml(config("fast_lio2"))


def _scenario(name: str) -> Scenario:
    return load_scenario(SCENARIO_DIR / f"{name}.yaml")


def _first(name: str, steps: int) -> Episode:
    episode = episode_of(_scenario(name))
    return replace(episode, steps=episode.steps[:steps])


def test_the_region_moves_when_the_ball_touches_a_side() -> None:
    region = MapRegion((0.0, 0.0, 0.0), 40.0, 10.0, 1.5)  # ball 15 m, shift 5 m
    assert region.follow((4.9, 0.0, 0.0)) == []
    assert region.follow((5.0, 0.0, 0.0)) == [((-20.0, -20.0, -20.0), (-15.0, 20.0, 20.0))]
    assert (region.low, region.high) == ([-15.0, -20.0, -20.0], [25.0, 20.0, 20.0])
    # Along two axes at once: the second box starts from the cube that has already moved.
    assert region.follow((0.0, 6.0, 0.0)) == [
        ((20.0, -20.0, -20.0), (25.0, 20.0, 20.0)),
        ((-20.0, -20.0, -20.0), (20.0, -15.0, 20.0)),
    ]
    with pytest.raises(ValueError, match="map_side"):
        MapRegion((0.0, 0.0, 0.0), 30.0, 10.0, 1.5)


def test_what_the_estimator_needs() -> None:
    assert FastLio2(_params()).required_capabilities() == {Capability.LIDAR, Capability.IMU}
    for name, value in (("stride", 0), ("balance", 0.4), ("resolution", 0.0)):
        with pytest.raises(ParamError):
            _params().set(name, value)


@pytest.mark.parametrize(
    ("name", "steps", "ate", "rpe", "size", "rebuilt"),
    [
        ("hall01_lidar_loop", 41, 0.002728858453872677, 0.0019858656313998823, 1839, 27948),
        ("corridor04_lidar_degenerate", 81, 0.009367184434088252, 0.004590567342459357, 1174,
         21309),
    ],
)
def test_the_first_steps(
    name: str, steps: int, ate: float, rpe: float, size: int, rebuilt: int
) -> None:
    """Pinned to the double, as in C++."""
    episode, trace = _first(name, steps), io.StringIO()
    estimator = FastLio2(_params())
    metrics = evaluate(estimator.run(episode, TraceRecorder(trace)), episode)
    assert (metrics["ate_rmse"], metrics["rpe_rmse"]) == (ate, rpe)
    assert (len(estimator.tree), estimator.tree.rebuilt) == (size, rebuilt)
    events = [json.loads(line)["event"] for line in trace.getvalue().splitlines()]
    assert events.count("pose3_estimated") == events.count("pose_estimated") == steps
    # At most one point is left in every cube of the map, and none outside the region.
    cells = {tuple(math.floor(c / 0.5) for c in p) for p in estimator.map.tolist()}
    assert len(cells) == size
    assert estimator.region is not None
    assert (estimator.map >= estimator.region.low).all()
    assert (estimator.map < estimator.region.high).all()


def test_without_noise() -> None:
    """What is left comes from planes fitted across edges and from the integration between IMU
    samples. FAST-LIO has the same limit."""
    scenario = _scenario("hall01_lidar_loop")
    assert scenario.lidar is not None and scenario.imu is not None
    clean = replace(
        scenario,
        lidar=replace(scenario.lidar, sigma_range=0.0),
        imu=replace(scenario.imu, sigma_gyro=0.0, sigma_accel=0.0, sigma_gyro_walk=0.0,
                    sigma_accel_walk=0.0),
    )
    episode = episode_of(clean)
    episode = replace(episode, steps=episode.steps[:41])
    estimator = FastLio2(_params())
    estimator.run(episode, None)
    truth = episode.steps[-1].gt3
    assert estimator.filter is not None and truth is not None
    assert math.dist(estimator.filter.pose.t, truth.t) < 0.01
