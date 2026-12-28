"""SE(3): group laws, conversions, Exp/Log accuracy, and the numbers C++ pins too."""

import math

import numpy as np
import pytest

from slam.core import se3
from slam.core.geometry import pose_compose
from slam.core.rng import Rng
from slam.core.types import Pose, Pose3, Rotation, Twist, Vec3

GOLDEN = [
    "0x1.2138181e540bbp+0", "-0x1.abae675a8e332p+0", "0x1.023ca435cd9bdp-1",
    "-0x1.93a501319bee9p-2", "-0x1.fd627987d68a1p+0", "0x1.160b99a7df09ep+0",
    "0x1.51d7f50a01291p-2", "0x1.921a3e709e133p-1", "0x1.4b8ddcb002473p+0",
]
GOLDEN_SMALL = [
    "0x1.e1371f56c621cp-1", "0x1.ffd44ff8e4fb4p+0", "0x1.82822d6111265p+1",
    "0x1.fffffffffffffp-1", "0x1.0000000000000p+1", "0x1.8000000000000p+1",
]
GOLDEN_QUATERNION = [
    "0x1.8b5fd082c1eacp-3", "0x1.32db52a525cccp-8", "0x1.ca840a8a03e45p-1",
    "0x1.9a84e1854f5c1p-2",
]


def _vec(rng: Rng, scale: float) -> Vec3:
    return (rng.gaussian(0.0, scale), rng.gaussian(0.0, scale), rng.gaussian(0.0, scale))


def _matrix(r: Rotation) -> np.ndarray:
    return np.array(r).reshape(3, 3)


def _hat(v: Vec3) -> np.ndarray:
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def _close(a: Pose3, b: Pose3, tol: float) -> None:
    assert a.r == pytest.approx(b.r, abs=tol)
    assert a.t == pytest.approx(b.t, abs=tol)


def test_golden_values() -> None:
    # The C++ test_se3 pins the same bits.
    a = se3.from_degrees((1.0, -2.0, 0.5, 10.0, -20.0, 130.0))
    b = se3.se3_exp((0.3, -0.2, 0.1), (0.5, 0.25, -1.0))
    c = se3.compose(a, b)
    rho, phi = se3.se3_log(c)
    assert [x.hex() for x in (*c.t, *rho, *phi)] == GOLDEN
    small = se3.se3_exp((1.0, 2.0, 3.0), (0.01, -0.02, 0.03))
    assert [x.hex() for x in (*small.t, *se3.se3_log(small)[0])] == GOLDEN_SMALL
    assert [x.hex() for x in se3.to_quaternion(a.r)] == GOLDEN_QUATERNION


def test_group_laws() -> None:
    rng = Rng(1)
    for _ in range(50):
        a, b, c = (se3.se3_exp(_vec(rng, 2.0), _vec(rng, 1.0)) for _ in range(3))
        p = _vec(rng, 3.0)
        _close(se3.compose(se3.compose(a, b), c), se3.compose(a, se3.compose(b, c)), 1e-13)
        _close(se3.compose(a, se3.inverse(a)), Pose3(se3.IDENTITY, (0.0, 0.0, 0.0)), 1e-14)
        expected = se3.act(a, se3.act(b, p))
        assert se3.act(se3.compose(a, b), p) == pytest.approx(expected, abs=1e-13)
        assert se3.act_inverse(a, se3.act(a, p)) == pytest.approx(p, abs=1e-13)
        assert se3.act(se3.inverse(a), p) == pytest.approx(se3.act_inverse(a, p), abs=1e-13)
        r = _matrix(a.r)
        assert r @ r.T == pytest.approx(np.eye(3), abs=1e-14)
        assert np.linalg.det(r) == pytest.approx(1.0, abs=1e-14)


def test_from_rpy_is_yaw_pitch_roll() -> None:
    def about(axis: Vec3, angle: float) -> np.ndarray:
        return _matrix(se3.so3_exp((axis[0] * angle, axis[1] * angle, axis[2] * angle)))

    roll, pitch, yaw = 0.3, -0.7, 2.1
    expected = about((0, 0, 1), yaw) @ about((0, 1, 0), pitch) @ about((1, 0, 0), roll)
    assert _matrix(se3.from_rpy(roll, pitch, yaw)) == pytest.approx(expected, abs=1e-15)


def test_the_planar_pose_undoes_lift_and_reads_the_yaw() -> None:
    a = Pose(1.5, -0.7, 2.9)
    got = se3.planar_pose(se3.lift(a))
    assert (got.x, got.y) == (a.x, a.y) and math.isclose(got.theta, a.theta, abs_tol=1e-15)
    tilted = se3.planar_pose(Pose3(se3.from_rpy(0.2, -0.3, 1.1), (1.0, 2.0, 3.0)))
    assert math.isclose(tilted.theta, 1.1, abs_tol=1e-15)


def test_lift_agrees_with_planar_composition() -> None:
    p, u = Pose(1.0, 2.0, 0.7), Twist(0.5, -0.3, 0.4)
    _close(se3.compose(se3.lift(p), se3.lift(Pose(u.dx, u.dy, u.dtheta))),
           se3.lift(pose_compose(p, u)), 1e-15)


@pytest.mark.parametrize("angle", [0.0, 1e-9, 1e-4, 0.09999, 0.1, 0.10001, 1.0, 3.0, math.pi])
def test_exp_matches_the_power_series_and_log_inverts_it(angle: float) -> None:
    axis = (2 / 7, -3 / 7, 6 / 7)
    phi: Vec3 = (axis[0] * angle, axis[1] * angle, axis[2] * angle)
    rho = (0.4, -1.1, 0.8)
    twist = np.zeros((4, 4))
    twist[:3, :3], twist[:3, 3] = _hat(phi), rho
    expected, term = np.eye(4), np.eye(4)
    for k in range(1, 40):
        term = term @ twist / k
        expected = expected + term
    pose = se3.se3_exp(rho, phi)
    assert _matrix(pose.r) == pytest.approx(expected[:3, :3], abs=1e-14)
    assert np.array(pose.t) == pytest.approx(expected[:3, 3], abs=1e-14)
    rho_back, phi_back = se3.se3_log(pose)
    # At pi both signs of the axis describe the same rotation.
    if angle == math.pi:
        assert se3.so3_exp(phi_back) == pytest.approx(pose.r, abs=1e-14)
        assert math.sqrt(sum(x * x for x in phi_back)) == pytest.approx(math.pi, abs=1e-14)
    else:
        assert phi_back == pytest.approx(phi, abs=1e-14)
        assert rho_back == pytest.approx(rho, abs=1e-13)


@pytest.mark.parametrize("phi", [(0.1, 0.2, 0.3), (3.0, 0.2, 0.1), (0.2, 3.0, 0.1),
                                 (0.1, -0.2, 3.0), (0.1, 0.2, -3.0), (0.0, -3.1, 0.3)])
def test_quaternion_round_trip_in_every_branch(phi: Vec3) -> None:
    r = se3.so3_exp(phi)
    q = se3.to_quaternion(r)
    assert q[3] >= 0.0
    assert math.sqrt(sum(x * x for x in q)) == pytest.approx(1.0, abs=1e-15)
    assert se3.from_quaternion(q) == pytest.approx(r, abs=1e-14)
    angle = math.sqrt(sum(x * x for x in phi))
    assert q[3] == pytest.approx(math.cos(angle / 2), abs=1e-14)


# --- Jacobians, adjoint and interpolation ---

TWISTS = [
    ((0.4, -1.1, 0.8), (0.0, 0.0, 0.0)),
    ((0.4, -1.1, 0.8), (1e-5, -2e-5, 1e-5)),
    ((0.4, -1.1, 0.8), (0.02, -0.09, 0.03)),
    ((0.4, -1.1, 0.8), (0.3, -0.9, 0.31)),
    ((-0.7, 0.2, 1.5), (0.31, 0.95, -0.2)),
    ((-0.7, 0.2, 1.5), (1.2, -2.0, 1.4)),
]


def _exp6(xi: np.ndarray) -> Pose3:
    return se3.se3_exp((xi[0], xi[1], xi[2]), (xi[3], xi[4], xi[5]))


def _log6(a: Pose3) -> np.ndarray:
    rho, phi = se3.se3_log(a)
    return np.array([*rho, *phi])


@pytest.mark.parametrize(("rho", "phi"), TWISTS)
def test_jacobians_are_derivatives_of_exp(rho: Vec3, phi: Vec3) -> None:
    xi = np.array([*rho, *phi])
    base = se3.inverse(_exp6(xi))
    h = 1e-5
    left, right = np.zeros((6, 6)), np.zeros((6, 6))
    for k in range(6):
        d = h * np.eye(6)[k]
        hi, lo = _exp6(xi + d), _exp6(xi - d)
        left[:, k] = (_log6(se3.compose(hi, base)) - _log6(se3.compose(lo, base))) / (2 * h)
        right[:, k] = (_log6(se3.compose(base, hi)) - _log6(se3.compose(base, lo))) / (2 * h)
    jl = np.array(se3.se3_left_jacobian(rho, phi))
    jr = np.array(se3.se3_left_jacobian((-rho[0], -rho[1], -rho[2]), (-phi[0], -phi[1], -phi[2])))
    assert jl == pytest.approx(left, abs=1e-9)
    assert jr == pytest.approx(right, abs=1e-9)
    assert jl[3:, 3:] == pytest.approx(_matrix(se3.so3_left_jacobian(phi)), abs=0)
    # Exp(xi + d) = Exp(xi) Exp(Jr d) = Exp(Jl d) Exp(xi), hence Jl = Ad(Exp xi) Jr.
    assert np.array(se3.adjoint(_exp6(xi))) @ jr == pytest.approx(jl, abs=1e-14)
    assert np.array(se3.se3_left_jacobian_inverse(rho, phi)) @ jl == pytest.approx(
        np.eye(6), abs=1e-14
    )
    inverse = _matrix(se3.so3_left_jacobian_inverse(phi))
    assert inverse @ jl[3:, 3:] == pytest.approx(np.eye(3), abs=1e-14)


def test_jacobian_series_meet_the_closed_forms() -> None:
    """On both sides of each switch the entries differ by the change of the angle only."""
    for angle in (0.1, 1.0):
        below, above = (
            np.array(se3.se3_left_jacobian((1.0, 2.0, 3.0), (0.6 * a, 0.0, 0.8 * a)))
            for a in (angle * (1 - 1e-13), angle * (1 + 1e-13))
        )
        assert below == pytest.approx(above, abs=2e-12)


def test_adjoint_moves_a_perturbation_to_the_other_side() -> None:
    rng = Rng(4)
    for _ in range(20):
        a = _exp6(np.array([rng.gaussian() for _ in range(6)]))
        b = se3.se3_exp((1.0, 2.0, 3.0), (0.0, 1.0, 0.0))
        xi = np.array([0.3 * rng.gaussian() for _ in range(6)])
        moved = np.array(se3.adjoint(a)) @ xi
        _close(se3.compose(a, _exp6(xi)), se3.compose(_exp6(moved), a), 1e-13)
        product = np.array(se3.adjoint(a)) @ np.array(se3.adjoint(b))
        assert np.array(se3.adjoint(se3.compose(a, b))) == pytest.approx(product, abs=1e-13)
    v, w = (0.3, -1.0, 2.0), (1.5, 0.2, -0.4)
    assert se3.rotate(se3.skew(v), w) == pytest.approx(tuple(np.cross(v, w)), abs=1e-15)


def test_interpolation_has_constant_body_velocity() -> None:
    a = se3.from_degrees((1.0, -2.0, 0.5, 10.0, -20.0, 130.0))
    b = se3.from_degrees((0.0, 1.0, 1.5, -40.0, 30.0, -90.0))
    _close(se3.interpolate(a, b, 0.0), a, 1e-14)
    _close(se3.interpolate(a, b, 1.0), b, 1e-14)
    steps = [se3.interpolate(a, b, k / 8) for k in range(9)]
    velocity = [_log6(se3.compose(se3.inverse(steps[k]), steps[k + 1])) for k in range(8)]
    for v in velocity:
        assert v == pytest.approx(velocity[0], abs=1e-14)


def test_quarter_circle_example_of_the_page() -> None:
    """Speed pi/2 forward while turning by pi/2: a quarter circle of radius 1."""
    arc = se3.se3_exp((math.pi / 2, 0.0, 0.0), (0.0, 0.0, math.pi / 2))
    assert arc.t == pytest.approx((1.0, 1.0, 0.0), abs=1e-15)


def test_jacobian_bits_shared_with_cpp() -> None:
    near = se3.se3_left_jacobian((1.0, 2.0, 3.0), (0.1, -0.2, 0.3))
    far = se3.se3_left_jacobian_inverse((1.0, 2.0, 3.0), (1.1, -0.2, 0.7))
    ad = se3.adjoint(se3.from_degrees((1.0, -2.0, 0.5, 10.0, -20.0, 130.0)))
    assert [near[0][4].hex(), near[2][5].hex(), far[0][4].hex(), far[1][1].hex(),
            ad[0][4].hex()] == GOLDEN_JACOBIAN


GOLDEN_JACOBIAN = [
    "-0x1.77af8a14bd58cp+0",
    "0x1.98c6d7765cfd2p-4",
    "0x1.ab7b11b093d44p+0",
    "0x1.b545a7c82168bp-1",
    "0x1.a6f35ac1e41e0p-7",
]
