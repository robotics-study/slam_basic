"""inertial.imu_model and inertial.imu_preintegration: the closed forms against the
integration, the Allan variance against the noise it measures, keyframe smoothing."""

import math

import numpy as np
import pytest
from conftest import SCENARIO_DIR

from slam.core.least_squares import zeros
from slam.core.preintegration import preintegrate
from slam.core.rng import Rng
from slam.core.se3 import IDENTITY, multiply, so3_exp, so3_log, transpose
from slam.core.strapdown import (
    ImuBias,
    ImuNoise,
    NavState,
    align_at_rest,
    linearize,
    propagate_covariance,
)
from slam.core.types import Episode, ImuSample, Pose3, Vec3
from slam.demos.demo_common import episode_of
from slam.inertial.imu_model import (
    allan_deviation,
    allan_model,
    cluster_sizes,
    dead_reckon,
    drift,
    fit_allan,
    gyro_bias_drift,
    record_at_rest,
)
from slam.inertial.imu_preintegration import correction_error, pose_residual, smooth
from slam.maps.loader import load_scenario

GRAVITY: Vec3 = (0.0, 0.0, -9.81)
QUIET = ImuNoise(0.0, 0.0)


def _rest(seconds: float, dt: float, gyro: Vec3, accel: Vec3) -> list[ImuSample]:
    force = (accel[0], accel[1], accel[2] + 9.81)
    return [ImuSample(k * dt, gyro, force) for k in range(round(seconds / dt) + 1)]


def test_a_constant_bias_drifts_as_the_closed_forms_say() -> None:
    accel = dead_reckon(_rest(20, 0.01, (0, 0, 0), (0.05, 0, 0)), NavState(), ImuBias(), GRAVITY)
    gyro = dead_reckon(_rest(20, 0.01, (0, 0.01, 0), (0, 0, 0)), NavState(), ImuBias(), GRAVITY)
    for t in (5, 10, 20):
        expected = drift(t, 0.05, 0.01, QUIET, 9.81)
        assert accel[100 * t].p[0] == pytest.approx(expected.accel_bias, rel=1e-12)
        assert gyro[100 * t].p[0] == pytest.approx(gyro_bias_drift(t, 0.01, 9.81), rel=1e-5)
        # The cubic law is the leading term, off by (bias t)^2 / 20.
        ratio = gyro_bias_drift(t, 0.01, 9.81) / expected.gyro_bias
        assert ratio == pytest.approx(1 - (0.01 * t) ** 2 / 20, abs=1e-5)
    assert gyro[1000].p[0] / gyro[500].p[0] == pytest.approx(8.0, rel=0.01)
    # A bias that is subtracted leaves nothing.
    known = dead_reckon(_rest(5, 0.01, (0, 0.01, 0), (0.05, 0, 0)), NavState(),
                        ImuBias((0, 0.01, 0), (0.05, 0, 0)), GRAVITY)  # fmt: skip
    assert known[-1].p == pytest.approx((0, 0, 0), abs=1e-12)


@pytest.mark.parametrize(
    ("name", "noise"),
    [
        ("accel_noise", ImuNoise(0.0, 0.02)),
        ("gyro_noise", ImuNoise(0.002, 0.0)),
        ("accel_walk", ImuNoise(0.0, 0.0, 0.0, 1e-3)),
        ("gyro_walk", ImuNoise(0.0, 0.0, 1e-4, 0.0)),
    ],
)
def test_the_propagated_covariance_has_the_closed_form_spread(name: str, noise: ImuNoise) -> None:
    step = linearize(IDENTITY, (0, 0, 0), (0, 0, 9.81), 0.01)
    cov = zeros(15, 15)
    for _ in range(1000):
        cov = propagate_covariance(step, cov, noise)
    expected = getattr(drift(10.0, 0.0, 0.0, noise, 9.81), name)
    assert math.sqrt(cov[3][3]) == pytest.approx(expected, rel=2e-3)


def test_allan_deviation_of_white_noise_and_of_a_random_walk() -> None:
    dt = 0.1
    assert allan_deviation([1.5] * 100, dt, [1, 7]) == pytest.approx([0.0, 0.0], abs=1e-12)
    # By hand: averages of successive pairs 1, 3, 2 -> differences over overlapping pairs.
    assert allan_deviation([1.0, 3.0, 2.0], 1.0, [1]) == pytest.approx([math.sqrt(5 / 4)])
    sizes = [1, 10, 100]
    white = allan_deviation(record_at_rest(40000, dt, 0.3, 0.0, Rng(3)), dt, sizes)
    assert white == pytest.approx([allan_model(m * dt, 0.3, 0.0) for m in sizes], rel=0.06)
    walk = allan_deviation(record_at_rest(40000, dt, 0.0, 0.2, Rng(3)), dt, sizes[1:])
    assert walk == pytest.approx([allan_model(m * dt, 0.0, 0.2) for m in sizes[1:]], rel=0.12)


def test_the_fit_recovers_the_densities() -> None:
    taus = [0.02 * 2**k for k in range(14)]
    exact = [allan_model(tau, 0.002, 1e-4) for tau in taus]
    assert fit_allan(taus, exact) == pytest.approx((0.002, 1e-4), rel=1e-9)
    readings = record_at_rest(60000, 0.05, 0.002, 1e-4, Rng(11))
    sizes = cluster_sizes(len(readings), 5)
    assert sizes[0] == 1 and sizes == sorted(set(sizes)) and 9 * sizes[-1] <= len(readings)
    density, walk = fit_allan(
        [m * 0.05 for m in sizes], allan_deviation(readings, 0.05, sizes)
    )
    assert density == pytest.approx(0.002, rel=0.02)
    assert walk == pytest.approx(1e-4, rel=0.25)
    # A falling curve that is steeper than white noise gives no negative density.
    assert fit_allan([1.0, 2.0], [1.0, 0.5])[1] == 0.0


def _episode(name: str) -> tuple[Episode, list[ImuSample]]:
    episode = episode_of(load_scenario(SCENARIO_DIR / f"{name}.yaml"))
    return episode, [s for step in episode.steps for s in step.imu or ()]


def test_initialization_at_rest_reduces_the_drift() -> None:
    episode, samples = _episode("room03_imu_rest")
    assert episode.start is not None
    start = episode.start.pose
    found = align_at_rest([s for s in samples if s.stamp <= 5.5], 9.81)
    truth = episode.steps[0].imu_gt
    assert truth is not None
    assert found.bias.gyro == pytest.approx(truth.gyro_bias, abs=0.004)
    # The horizontal accelerometer bias, 0.16 m/s^2, stays in the tilt: 0.16 / 9.81 rad.
    tilt = so3_log(multiply(transpose(found.r), start.r))
    assert math.hypot(tilt[0], tilt[1]) == pytest.approx(0.16 / 9.81, abs=0.003)
    moving = [s for s in samples if s.stamp >= 5.5]
    raw = dead_reckon(moving, NavState(start.r, start.t), ImuBias(), GRAVITY)
    aligned = dead_reckon(moving, NavState(found.r, start.t), found.bias, GRAVITY)

    def error(states: list[NavState], seconds: int) -> float:
        gt = episode.steps[55 + 10 * seconds].gt3
        assert gt is not None
        return math.dist(states[200 * seconds].p, gt.t)

    assert error(raw, 5) > 5 * error(aligned, 5)
    assert error(raw, 10) > 4 * error(aligned, 10)


def test_correction_error_grows_quadratically_with_the_bias_change() -> None:
    samples = _episode("room03_imu_walk")[1][1000:1101]
    noise = ImuNoise(0.002, 0.02, 1e-4, 1e-3)
    pre = preintegrate(samples, ImuBias(), noise)
    small, large = (
        correction_error(samples, pre, ImuBias((d, d, d), (d, d, d)), noise) for d in (0.01, 0.02)
    )
    for part in ("rotation", "position", "velocity"):
        a, b = getattr(small.first_order, part), getattr(large.first_order, part)
        assert b / a == pytest.approx(4.0, rel=0.03)
        a, b = getattr(small.uncorrected, part), getattr(large.uncorrected, part)
        assert b / a == pytest.approx(2.0, rel=0.03)
        assert getattr(small.first_order, part) < 0.02 * getattr(small.uncorrected, part)


def test_pose_residual_jacobian() -> None:
    pose = Pose3(so3_exp((0.3, -0.2, 0.9)), (1.0, 2.0, 3.0))
    residual = pose_residual(0, pose, 0.01, 0.02)
    value = [*so3_exp((0.1, 0.4, 1.0)), 1.2, 2.1, 2.7, *([0.0] * 9)]

    def moved(k: int, h: float) -> list[float]:
        d = [h if i == k else 0.0 for i in range(3)]
        r = multiply(tuple(value[:9]), so3_exp((d[0], d[1], d[2])))  # type: ignore[arg-type]
        return [*r, *(value[9 + i] + (h if k == 3 + i else 0.0) for i in range(12))]

    jacobian = np.array(residual.evaluate([value])[1][0])
    for k in range(15):
        ahead, behind = (residual.evaluate([moved(k, h)])[0] for h in (1e-6, -1e-6))
        numeric = (np.array(ahead) - np.array(behind)) / 2e-6
        assert jacobian[:, k] == pytest.approx(numeric, abs=1e-8)


def test_keyframe_poses_and_the_factor_recover_velocity_and_biases() -> None:
    episode, samples = _episode("room03_imu_walk")
    frames = [50 + 5 * k for k in range(9)]
    segments = [samples[20 * a:20 * b + 1] for a, b in zip(frames, frames[1:], strict=False)]
    rng = Rng(4)

    def noise(sigma: float) -> Vec3:
        return rng.gaussian(0, sigma), rng.gaussian(0, sigma), rng.gaussian(0, sigma)

    poses = []
    for k in frames:
        gt = episode.steps[k].gt3
        assert gt is not None
        d = noise(0.005)
        poses.append(Pose3(multiply(gt.r, so3_exp(noise(0.002))),
                           (gt.t[0] + d[0], gt.t[1] + d[1], gt.t[2] + d[2])))  # fmt: skip
    found = smooth(segments, poses, 0.002, 0.005, ImuNoise(0.002, 0.02, 1e-4, 1e-3), GRAVITY)
    assert found.result.status == "converged"
    # chi2 with 9 * 6 + 8 * 15 - 9 * 15 = 39 degrees of freedom.
    assert 15 < found.result.history[-1].cost < 75
    truth = episode.steps[frames[4]].imu_gt
    assert truth is not None
    assert math.dist(found.states[4].v, truth.velocity) < 0.02
    assert math.dist(found.biases[4].gyro, truth.gyro_bias) < 0.005
    assert math.dist(found.biases[4].accel, truth.accel_bias) < 0.08
