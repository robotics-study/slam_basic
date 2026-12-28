"""The IMU: exact readings, the order at which integrating them recovers the trajectory,
noise statistics, step timing, and independence from the other inputs of a run."""

import math
from dataclasses import replace

import numpy as np
import pytest
from conftest import SCENARIO_DIR

from slam.core.estimator import Capability, check_capabilities, provided_capabilities
from slam.core.imu import ImuSimulator, specific_force
from slam.core.se3 import from_degrees, multiply, rotate, so3_exp, so3_log, transpose
from slam.core.sim import build_episode
from slam.core.trajectory import Spline
from slam.core.types import Episode, ImuConfig, ImuSample, SplineConfig, Vec3, Vec6
from slam.demos.demo_common import episode_of
from slam.maps.loader import Scenario, load_scenario

IDEAL = ImuConfig(1, 0.0, 0.0, 0.0, 0.0)


def _scenario(name: str) -> Scenario:
    return load_scenario(SCENARIO_DIR / f"{name}.yaml")


def _samples(spline: Spline, config: ImuConfig, seed: int = 1) -> list[ImuSample]:
    simulator = ImuSimulator(config, spline, seed)
    return [s for t in range(spline.steps) for s in simulator.at(t)[0]]


def _integration_error(spline: Spline, per_tick: int, order: int) -> tuple[float, float]:
    """Position and attitude error after integrating ideal samples from the true start
    state, with the left end of each interval (order 1) or the mean of both ends (order 2)."""
    samples = _samples(spline, replace(IDEAL, per_tick=per_tick))
    start = spline.state(0.0)
    r, v, p = start.pose.r, np.array(start.velocity), np.array(start.pose.t)
    gravity = np.array([0.0, 0.0, -IDEAL.gravity])
    for a, b in zip(samples, samples[1:], strict=False):
        dt = b.stamp - a.stamp
        rate = np.array(a.gyro) if order == 1 else (np.array(a.gyro) + np.array(b.gyro)) / 2
        r_next = multiply(r, so3_exp(tuple(rate * dt)))  # type: ignore[arg-type]
        accel = np.array(rotate(r, a.accel)) + gravity
        if order == 2:
            accel = (accel + np.array(rotate(r_next, b.accel)) + gravity) / 2
        p = p + v * dt + (accel * dt * dt / 2 if order == 2 else 0.0)
        v = v + accel * dt
        r = r_next
    end = spline.state(samples[-1].stamp).pose
    turn = so3_log(multiply(transpose(end.r), r))
    return float(np.linalg.norm(p - end.t)), float(np.linalg.norm(turn))


@pytest.mark.parametrize("order", [1, 2])
def test_integrating_ideal_samples_recovers_the_trajectory(order: int) -> None:
    config = _scenario("room03_imu_walk").spline
    assert config is not None
    spline = Spline(replace(config, control=config.control[:23]))  # 10 s
    errors = [_integration_error(spline, n, order) for n in (10, 20, 40)]
    for coarse, fine in zip(errors, errors[1:], strict=False):
        for e_coarse, e_fine in zip(coarse, fine, strict=True):
            assert math.log2(e_coarse / e_fine) == pytest.approx(order, abs=0.1)
    if order == 2:
        assert errors[-1][0] < 1e-4 and errors[-1][1] < 1e-5


def test_at_rest_the_accelerometer_reads_the_reaction_to_gravity() -> None:
    tilted: Vec6 = (0.0, 0.0, 0.0, 30.0, 0.0, 70.0)
    spline = Spline(SplineConfig(0.1, 0.1, (tilted,) * 4))
    first = _samples(spline, IDEAL)[0]
    assert first.gyro == (0.0, 0.0, 0.0)
    # A roll of 30 degrees moves half of the reaction into the y axis.
    assert first.accel == pytest.approx((0.0, 9.81 / 2, 9.81 * math.sqrt(3) / 2), abs=1e-14)
    assert _samples(spline, replace(IDEAL, gravity=0.0))[0].accel == (0.0, 0.0, 0.0)


def test_circular_motion_reads_the_centripetal_acceleration() -> None:
    # Dense control points on a circle of radius 2 m at 1 rad/s.
    knot = 0.05
    circle = tuple(
        (2 * math.cos(a), 2 * math.sin(a), 0.0, 0.0, 0.0, math.degrees(a) + 90.0)
        for a in ((k - 1) * knot for k in range(10))
    )
    state = Spline(SplineConfig(0.05, knot, circle)).state(0.17)
    assert state.angular_rate == pytest.approx((0.0, 0.0, 1.0), abs=1e-12)
    force = specific_force(state, 9.81)
    assert force == pytest.approx((0.0, 2.0, 9.81), abs=2e-3)  # to the left, toward the center


def test_white_noise_and_random_walk_have_the_declared_densities() -> None:
    still = SplineConfig(1.0, 1000.0, ((0.0,) * 6,) * 5)  # 2000 s at rest
    config = ImuConfig(10, 0.2, 0.5, 0.03, 0.07, (1.0, 2.0, 3.0), (-1.0, -2.0, -3.0), 0.0)
    dt = 0.1
    simulator = ImuSimulator(config, Spline(still), seed=7)
    steps = [simulator.at(t) for t in range(2001)]
    gyro = np.array([s.gyro for samples, _ in steps for s in samples])
    accel = np.array([s.accel for samples, _ in steps for s in samples])
    truth = steps[0][1]
    assert (truth.gyro_bias, truth.accel_bias) == (config.gyro_bias, config.accel_bias)
    for values, density, walk, biases in (
        (gyro, 0.2, 0.03, np.array([gt.gyro_bias for _, gt in steps])),
        (accel, 0.5, 0.07, np.array([gt.accel_bias for _, gt in steps])),
    ):
        # Per tick the bias moves by walk * sqrt(tick). 6000 draws: 3 % is over 3 sigma.
        moved = np.diff(biases, axis=0)
        assert moved.std() == pytest.approx(walk, rel=0.03)
        assert abs(moved.mean()) < 4 * walk / math.sqrt(moved.size)
        white = values[::10] - biases  # the last sample of a tick shares its bias
        assert white.std() == pytest.approx(density / math.sqrt(dt), rel=0.03)
        assert abs(white.mean()) < 4 * density / math.sqrt(dt * white.size)
        # Differencing removes the bias; successive white errors are uncorrelated.
        step = np.diff(values, axis=0)
        lag_one = float((step[1:] * step[:-1]).mean() / (step * step).mean())
        assert lag_one == pytest.approx(-0.5, abs=0.02)


def test_the_sampling_rate_does_not_change_the_integrated_noise() -> None:
    still = Spline(SplineConfig(1.0, 100.0, ((0.0,) * 6,) * 4))
    for per_tick in (5, 40):
        config = ImuConfig(per_tick, 0.3, 0.0, 0.0, 0.0)
        ends = []
        for seed in range(12):
            gyro = np.array([s.gyro for s in _samples(still, config, seed)[1:]])
            ends.append(gyro.reshape(100, per_tick, 3).sum(axis=1) / per_tick)  # rad per s
        assert np.array(ends).std() == pytest.approx(0.3, rel=0.05)


def _episode(sc: Scenario, imu: ImuConfig | None) -> Episode:
    return build_episode(
        sc.grid, [], math.inf, sc.sensor, sc.landmarks, sc.sigma_xy, sc.sigma_theta, sc.seed,
        spline=sc.spline, imu=imu,
    )


def test_samples_are_split_among_the_steps_by_time() -> None:
    sc = _scenario("room03_imu_walk")
    episode = episode_of(sc)
    assert sc.imu is not None and sc.spline is not None
    assert [len(s.imu or ()) for s in episode.steps[:3]] == [1, 20, 20]
    spline = Spline(sc.spline)
    last = -1.0
    for step in episode.steps:
        assert step.imu is not None and step.stamp is not None and step.imu_gt is not None
        assert step.imu[-1].stamp == step.stamp  # exactly
        for sample in step.imu:
            assert sample.stamp > last
            last = sample.stamp
        state = spline.state(step.stamp)
        assert step.gt3 == state.pose and step.imu_gt.velocity == state.velocity
    assert episode.start is not None
    assert episode.start.pose == episode.steps[0].gt3
    assert episode.start.velocity == spline.state(0.0).velocity


def test_sensors_run_at_their_own_rates() -> None:
    episode = episode_of(_scenario("room03_camera_imu"))
    for step in episode.steps:
        assert (step.obs is not None) == (step.t % 10 == 0)
        assert (step.features is not None) == (step.t % 2 == 0)
        assert step.imu is not None and step.scan is None
    # The known extrinsic takes the body to the camera.
    eye, body = episode.steps[4].camera_gt, episode.steps[4].gt3
    assert eye is not None and body is not None and episode.body_camera is not None
    assert eye.r == pytest.approx(multiply(body.r, episode.body_camera.r), abs=1e-15)
    assert episode.body_camera.t == (0.15, 0.0, 0.1)


def test_the_imu_leaves_every_other_input_untouched() -> None:
    sc = _scenario("room03_imu_walk")
    with_imu, without = _episode(sc, sc.imu), _episode(sc, None)
    for a, b in zip(with_imu.steps, without.steps, strict=True):
        assert replace(a, imu=None, imu_gt=None) == b


def test_changing_one_sigma_scales_only_its_own_error() -> None:
    sc = _scenario("room03_imu_rest")
    assert sc.imu is not None and sc.spline is not None
    spline = Spline(replace(sc.spline, control=sc.spline.control[:6]))
    clean = _samples(spline, replace(sc.imu, sigma_gyro=0.0))
    noisy = _samples(spline, sc.imu)
    double = _samples(spline, replace(sc.imu, sigma_gyro=2 * sc.imu.sigma_gyro))

    def error(a: Vec3, b: Vec3) -> np.ndarray:
        return np.array(a) - np.array(b)

    for c, n, d in zip(clean, noisy, double, strict=True):
        assert c.accel == n.accel == d.accel
        assert error(d.gyro, c.gyro) == pytest.approx(2 * error(n.gyro, c.gyro), abs=1e-14)


def test_the_rest_scenario_starts_at_rest() -> None:
    sc = _scenario("room03_imu_rest")
    assert sc.imu is not None and sc.spline is not None
    episode = episode_of(sc)
    still = [s for step in episode.steps for s in step.imu or () if s.stamp <= 5.5]
    assert len(still) == 1101
    start = from_degrees(sc.spline.control[0])
    assert all(step.gt3 == start for step in episode.steps if (step.stamp or 0.0) <= 5.5)
    # The mean rate is the gyro bias: 0.002 / sqrt(5.5 s) = 0.0009 rad/s of white noise.
    mean = np.mean([s.gyro for s in still], axis=0)
    assert mean == pytest.approx(sc.imu.gyro_bias, abs=0.004)
    assert np.linalg.norm(episode.steps[-1].imu_gt.velocity) > 0.3  # type: ignore[union-attr]


def test_imu_capability_and_the_need_for_a_spline() -> None:
    sc = _scenario("room03_imu_walk")
    provided = provided_capabilities(sc.sensor, sc.loops, sc.camera, sc.imu)
    assert provided == {Capability.LANDMARKS, Capability.IMU}
    check_capabilities("eskf", {Capability.IMU}, provided)
    with pytest.raises(ValueError, match="eskf needs imu; the scenario provides landmarks"):
        check_capabilities("eskf", {Capability.IMU}, provided - {Capability.IMU})
    with pytest.raises(ValueError, match="an imu needs a spline"):
        build_episode(sc.grid, [(1.0, 1.0), (2.0, 1.0)], 0.5, sc.sensor, sc.landmarks,
                      0.0, 0.0, 1, imu=sc.imu)
