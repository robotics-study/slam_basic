"""core.deskew and lidar_odometry.motion_distortion: the corrections are exact for the motions
they assume, and the first-order formulas predict what is left otherwise."""

import math

import numpy as np
import pytest
from conftest import SCENARIO_DIR

from slam.core.deskew import (
    PoseAt,
    backward_propagation,
    constant_velocity,
    deskew,
    first_motion,
    integrated_gyro,
)
from slam.core.lidar import Lidar
from slam.core.se3 import IDENTITY, act, compose, inverse, rotate, se3_exp, se3_log, so3_exp
from slam.core.strapdown import ImuBias, NavState, advance, unbiased_mean
from slam.core.trajectory import Spline
from slam.core.types import Episode, ImuSample, Pose3, StartState, Vec3, Vec6
from slam.demos.demo_common import episode_of
from slam.lidar_odometry.motion_distortion import (
    METHODS,
    applied,
    body_points,
    body_velocity,
    coefficients,
    corrected,
    correction,
    motion,
    true_pose,
    velocity_rate,
)
from slam.maps.loader import load_scenario

PERIOD = 0.1
BIAS = (0.01, -0.008, 0.005)


@pytest.fixture(scope="module")
def hall() -> tuple[Episode, Spline, Lidar]:
    scenario = load_scenario(SCENARIO_DIR / "hall01_lidar_loop.yaml")
    episode = episode_of(scenario)
    assert scenario.spline is not None and episode.lidar is not None and episode.tick is not None
    return episode, Spline(scenario.spline), Lidar(episode.lidar, episode.tick)


def _apart(a: Pose3, b: Pose3) -> float:
    rho, phi = se3_log(compose(inverse(a), b))
    return max(abs(v) for v in (*rho, *phi))


def test_points_of_one_firing_share_their_pose() -> None:
    calls: list[float] = []

    def pose_at(offset: float) -> Pose3:
        calls.append(offset)
        return Pose3(IDENTITY, (offset, 0.0, 0.0))

    offset = np.array([-0.1, -0.1, -0.05, 0.0])
    assert deskew(np.ones((4, 3)), offset, pose_at)[:, 0].tolist() == [0.9, 0.9, 0.95, 1.0]
    assert calls == [-0.1, -0.05, 0.0]
    assert deskew(np.empty((0, 3)), np.empty(0), pose_at).shape == (0, 3)


def test_constant_velocity_reaches_both_ends_of_the_sweep() -> None:
    step = se3_exp((0.3, 0.1, -0.05), (0.1, -0.2, 0.4))
    pose_at = constant_velocity(step, PERIOD)
    assert _apart(pose_at(0.0), Pose3(IDENTITY, (0.0, 0.0, 0.0))) == 0.0
    assert _apart(pose_at(-PERIOD), inverse(step)) < 1e-15
    half = pose_at(-PERIOD / 2)
    assert _apart(compose(half, half), inverse(step)) < 1e-15


def test_the_first_motion_keeps_the_start_velocity_and_rate() -> None:
    quarter = so3_exp((0.0, 0.0, math.pi / 2))
    got = first_motion(StartState(Pose3(quarter, (5.0, 5.0, 0.0)), (0.0, 2.0, 0.0)), PERIOD)
    assert got.r == IDENTITY and np.allclose(got.t, (0.2, 0.0, 0.0), atol=1e-15)
    start = StartState(Pose3(IDENTITY, (0.0, 0.0, 0.0)), (0.0, 0.0, 0.0), (0.0, 0.0, 2.0))
    turned = Pose3(so3_exp((0.0, 0.0, 2.0 * PERIOD)), (0.0, 0.0, 0.0))
    assert _apart(first_motion(start, PERIOD), turned) < 1e-15


def test_gyro_is_exact_for_constant_velocity_in_the_world_and_constant_rate() -> None:
    """The velocity is constant in world axes while the body turns, so the correction with a
    constant body velocity taken from the sweep before is not exact here."""
    rate, velocity = (0.4, -0.3, 2.0), (1.5, 0.2, -0.1)

    def pose(time: float) -> Pose3:
        turn = so3_exp((rate[0] * time, rate[1] * time, rate[2] * time))
        return Pose3(turn, (velocity[0] * time, velocity[1] * time, velocity[2] * time))

    end = 1.0
    biased: Vec3 = (rate[0] + BIAS[0], rate[1] + BIAS[1], rate[2] + BIAS[2])
    samples = [ImuSample(end - PERIOD + 0.02 * k, biased, (0.0, 0.0, 9.8)) for k in range(6)]
    samples[-1] = ImuSample(end, biased, (0.0, 0.0, 9.8))
    previous = compose(inverse(pose(end - 2 * PERIOD)), pose(end - PERIOD))
    gyro = integrated_gyro(samples, end, BIAS, previous, PERIOD)
    late = integrated_gyro(samples[3:], end, BIAS, previous, PERIOD)
    for offset in (0.0, -0.013, -0.04, -0.077, -PERIOD):
        truth = compose(inverse(pose(end)), pose(end + offset))
        assert _apart(gyro(offset), truth) < 1e-14
        # Before its first sample the rate is taken as constant, which it is here.
        assert _apart(late(offset), truth) < 1e-14
    # A bias that is left in turns the start of the sweep by -b D, up to the rotation of 0.2 rad
    # between the axes at the two ends.
    left = integrated_gyro(samples, end, (0.0, 0.0, 0.0), previous, PERIOD)(-PERIOD)
    _, phi = se3_log(compose(inverse(gyro(-PERIOD)), left))
    assert np.allclose(phi, [-PERIOD * b for b in BIAS], atol=1e-4)


def test_backward_propagation_returns_through_the_forward_states() -> None:
    """The midpoint step is undone exactly by the same step with -dt, so the states at the
    samples are those of the forward integration, whatever the readings, bias and gravity."""
    rng = np.random.default_rng(3)
    bias, gravity = ImuBias(BIAS, (0.08, -0.05, 0.1)), (0.1, -0.2, -9.8)
    samples = [
        ImuSample(0.02 * k, tuple(rng.normal(0.0, 3.0, 3)), tuple(rng.normal(0.0, 9.0, 3)))
        for k in range(6)
    ]
    states = [NavState(so3_exp((0.3, -0.2, 1.0)), (4.0, 5.0, 1.0), (1.2, -0.3, 0.1))]
    for a, b in zip(samples, samples[1:], strict=False):
        states.append(advance(states[-1], *unbiased_mean(a, b, bias), gravity, b.stamp - a.stamp))
    pose_at = backward_propagation(samples, states[-1], bias, gravity)
    back = inverse(Pose3(states[-1].r, states[-1].p))
    for sample, state in zip(samples, states, strict=True):
        want = compose(back, Pose3(state.r, state.p))
        assert _apart(pose_at(sample.stamp - samples[-1].stamp), want) < 1e-14
    # Between two samples the later part of the interval is run back.
    motion = unbiased_mean(samples[-2], samples[-1], bias)
    part = advance(states[-1], *motion, gravity, -0.005)
    assert _apart(pose_at(-0.005), compose(back, Pose3(part.r, part.p))) < 1e-14
    # Before the first sample its reading is kept.
    early = advance(states[0], *unbiased_mean(samples[0], samples[0], bias), gravity, -0.01)
    assert _apart(pose_at(-0.11), compose(back, Pose3(early.r, early.p))) < 1e-14


def test_first_order_errors_of_an_accelerated_motion() -> None:
    """Body velocity xi + t dxi along fixed axes: the pose is Exp of the integral exactly, and
    the three corrections leave the predicted errors up to second order in the motion."""
    xi: Vec6 = (0.02, 0.0, 0.0, 0.0, 0.0, 0.0)
    p: Vec3 = (4.0, -3.0, 1.0)
    dxi: Vec6 = (0.1, -0.05, 0.0, 0.0, 0.0, 0.02)

    def along(a: float, b: float) -> Pose3:
        z = [a * u + b * v for u, v in zip(xi, dxi, strict=True)]
        return se3_exp((z[0], z[1], z[2]), (z[3], z[4], z[5]))

    def pose(time: float) -> Pose3:
        return along(time, 0.5 * time * time)

    back = inverse(pose(0.0))
    before = compose(inverse(pose(-2 * PERIOD)), pose(-PERIOD))
    during = compose(inverse(pose(-PERIOD)), pose(0.0))
    corrections: dict[str, PoseAt] = {
        "none": lambda _: Pose3(IDENTITY, (0.0, 0.0, 0.0)),
        "previous": constant_velocity(before, PERIOD),
        "current": constant_velocity(during, PERIOD),
    }
    for method, pose_at in corrections.items():
        for offset in (-0.03, -0.05, -PERIOD):
            truth = act(compose(back, pose(offset)), p)
            got = np.subtract(act(pose_at(offset), p), truth)
            a, b = coefficients(method, offset, PERIOD)
            x = [a * u + b * v for u, v in zip(xi, dxi, strict=True)]
            want = applied((x[0], x[1], x[2], x[3], x[4], x[5]), p)
            assert np.allclose(got, want, atol=2e-6), (method, offset)


def test_largest_errors_within_a_sweep() -> None:
    """D^2 |dxi| at the start of the sweep for the previous velocity, D^2/8 |dxi| in its
    middle for the current one."""
    offsets = np.linspace(-PERIOD, 0.0, 1001)
    previous = [abs(coefficients("previous", d, PERIOD)[1]) for d in offsets]
    current = [abs(coefficients("current", d, PERIOD)[1]) for d in offsets]
    assert math.isclose(max(previous), PERIOD**2) and int(np.argmax(previous)) == 0
    assert math.isclose(max(current), PERIOD**2 / 8) and int(np.argmax(current)) == 500


def test_the_formulas_predict_the_error_in_the_hall(hall: tuple[Episode, Spline, Lidar]) -> None:
    episode, spline, lidar = hall
    square = {method: np.zeros(2) for method in METHODS}
    for t in range(100, 131, 6):
        step = episode.steps[t]
        assert step.cloud is not None and step.stamp is not None and step.imu is not None
        before = episode.steps[t - 1].imu
        assert before is not None
        cloud = lidar.decode(step.cloud)
        points, truth = body_points(lidar, cloud), true_pose(spline, step.stamp)
        xi = body_velocity(spline.state(step.stamp))
        dxi = velocity_rate(spline, step.stamp, PERIOD)
        samples = [before[-1], *step.imu]
        for method in METHODS:
            pose_at = correction(method, spline, step.stamp, PERIOD, samples, BIAS)
            got = corrected(points, cloud, pose_at, truth)
            assert math.isclose(got.rms, float(np.sqrt((got.errors**2).mean())), rel_tol=1e-12)
            total = 0.0
            for p, offset in zip(points[::10].tolist(), cloud.offset[::10].tolist(), strict=True):
                a, b = coefficients(method, offset, PERIOD)
                x = [a * u + b * v for u, v in zip(xi, dxi, strict=True)]
                total += float(np.sum(np.square(
                    applied((x[0], x[1], x[2], x[3], x[4], x[5]), (p[0], p[1], p[2])))))
            square[method] += (got.rms**2, total / len(points[::10]))
    rms = {method: np.sqrt(s / 6.0) for method, s in square.items()}
    for method in ("none", "previous", "current"):
        assert abs(rms[method][1] / rms[method][0] - 1.0) < 0.15, (method, rms[method])
    assert rms["none"][0] > 5.0 * rms["previous"][0] > 10.0 * rms["current"][0]
    assert rms["gyro"][0] < 0.3 * rms["previous"][0]


def test_the_errors_of_the_fast_turn(hall: tuple[Episode, Spline, Lidar]) -> None:
    """The sweep with the largest distortion, pinned to the double as in C++."""
    episode, spline, lidar = hall
    step, before = episode.steps[118], episode.steps[117].imu
    assert step.cloud is not None and step.imu is not None and before is not None
    cloud, samples = lidar.decode(step.cloud), [before[-1], *step.imu]
    points, truth = body_points(lidar, cloud), true_pose(spline, 11.8)
    got = {
        method: corrected(
            points, cloud, correction(method, spline, 11.8, PERIOD, samples, BIAS), truth
        ).rms
        for method in METHODS
    }
    assert got == {
        "none": 1.0304369024935796, "previous": 0.018058158068208027,
        "current": 0.002191607962500779, "gyro": 0.0033796194065147723,
    }


def test_motion_is_the_step_between_true_poses(hall: tuple[Episode, Spline, Lidar]) -> None:
    _, spline, _ = hall
    a, b = spline.pose(4.9), spline.pose(5.0)
    assert _apart(compose(a, motion(spline, 5.0, PERIOD)), b) < 1e-14
    velocity = body_velocity(spline.state(5.0))
    assert np.allclose(rotate(b.r, (velocity[0], velocity[1], velocity[2])),
                       spline.state(5.0).velocity)


def test_an_unknown_correction_and_an_empty_scan(hall: tuple[Episode, Spline, Lidar]) -> None:
    _, spline, lidar = hall
    with pytest.raises(ValueError, match="correction must be one of"):
        correction("imu", spline, 1.0, PERIOD, ())
    empty = lidar.decode((0,) * len(lidar.directions))
    truth = true_pose(spline, 1.0)
    assert corrected(body_points(lidar, empty), empty, truth, truth).rms == 0.0
