"""Visual-inertial localization with an iterated error-state Kalman filter.

The IMU propagates rotation, position, velocity, biases and gravity at the rate of its
samples, and every camera frame corrects them with the pixels of points whose positions
and ids are known (Solà, arXiv:1711.02508, for the error state; Bell & Cathey, IEEE TAC
38(2), 1993, for the iterated update). The filter itself is core/error_state. This module
adds the camera as a measurement, a gate against wrong matches and the start.

`iterations` = 1 is the error-state EKF. `yaw_error_deg` turns the assumed start away from
the declared one: it makes the first update nonlinear enough to tell the two apart.
C++ mirror: slam/inertial/error_state_kf.hpp.
"""

from __future__ import annotations

import math

from ..core.camera import project, projection_jacobian
from ..core.error_state import (
    DIM,
    Belief,
    InertialState,
    Information,
    Update,
    iterated_update,
    propagate,
)
from ..core.estimator import Capability, Estimator
from ..core.least_squares import Matrix, Vector, zeros
from ..core.params import ParamSet
from ..core.se3 import (
    IDENTITY,
    act_inverse,
    compose,
    from_rpy,
    multiply,
    rotate,
    skew,
    transpose,
)
from ..core.stats import chi2_quantile
from ..core.strapdown import ImuBias, ImuNoise, NavState
from ..core.trace import TraceRecorder
from ..core.types import (
    CameraConfig,
    EstimateResult,
    Feature,
    ImuSample,
    Pose,
    Pose3,
    StartState,
    Step,
    Vec3,
)

# The two angles and two positions (dtheta, dp) that a pixel depends on.
_POSE = 6


def pixel_error(
    camera: CameraConfig, body_camera: Pose3, nav: NavState, point: Vec3, pixel: Feature
) -> tuple[Vector, Matrix] | None:
    """Measured minus predicted pixel, and the 2x6 derivative of the prediction with respect
    to (dtheta, dp). None when the point is not at least `depth_min` in front of the camera."""
    back = transpose(nav.r)
    in_body = rotate(back, (point[0] - nav.p[0], point[1] - nav.p[1], point[2] - nav.p[2]))
    p = act_inverse(body_camera, in_body)
    if p[2] < camera.depth_min:
        return None
    u, v = project(camera, p)
    to_camera = transpose(body_camera.r)
    # A rotation of the body by dtheta moves the point by in_body x dtheta in body axes.
    by_angle = multiply(to_camera, skew(in_body))
    by_position = multiply(to_camera, back)
    h: Matrix = []
    for a, b, c in projection_jacobian(camera, p):
        row = [a * by_angle[k] + b * by_angle[3 + k] + c * by_angle[6 + k] for k in range(3)]
        row += [-(a * by_position[k] + b * by_position[3 + k] + c * by_position[6 + k])
                for k in range(3)]
        h.append(row)
    return [pixel.u - u, pixel.v - v], h


def squared_distance(r: Vector, h: Matrix, cov: Matrix, variance: float) -> float:
    """r^T (H P H^T + variance I)^-1 r for one pixel."""
    ph = zeros(2, _POSE)
    for a in range(2):
        for i in range(_POSE):
            for k in range(_POSE):
                ph[a][i] += h[a][k] * cov[k][i]
    s = [[variance, 0.0], [0.0, variance]]
    for a in range(2):
        for b in range(2):
            for k in range(_POSE):
                s[a][b] += ph[a][k] * h[b][k]
    det = s[0][0] * s[1][1] - s[0][1] * s[1][0]
    cross = s[0][1] + s[1][0]
    return (s[1][1] * r[0] * r[0] - cross * r[0] * r[1] + s[0][0] * r[1] * r[1]) / det


class ErrorStateKf(Estimator):
    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        get = params.get_float
        self._noise = ImuNoise(
            get("sigma_gyro"), get("sigma_accel"), get("sigma_gyro_walk"), get("sigma_accel_walk")
        )
        self._gravity = get("gravity")
        self._camera = CameraConfig(
            width=params.get_int("width"), height=params.get_int("height"),
            fx=get("fx"), fy=get("fy"), cx=get("cx"), cy=get("cy"),
            depth_min=get("min_depth"), depth_max=math.inf, sigma_pixel=get("sigma_pixel"),
        )
        self._iterations = params.get_int("iterations")
        self._tolerance = get("tolerance")
        self._gate = chi2_quantile(get("gate_probability"), 2)
        self._yaw_error = math.radians(get("yaw_error_deg"))
        self._sigma_yaw = math.radians(get("sigma_yaw_deg"))
        tilt = math.radians(get("sigma_tilt_deg"))
        self._sigmas = (
            tilt, get("sigma_position"), get("sigma_velocity"), get("sigma_gyro_bias"),
            get("sigma_accel_bias"), get("sigma_gravity"),
        )
        self._points: tuple[Vec3, ...] = ()
        self._body_camera = Pose3(IDENTITY, (0.0, 0.0, 0.0))
        self.belief: Belief | None = None  # after the last step
        self._last: ImuSample | None = None
        self._poses: list[Pose] = []

    @property
    def name(self) -> str:
        return "error_state_kf"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.IMU, Capability.CAMERA, Capability.CAMERA_IDS}

    def _begin(self) -> None:
        assert self.episode is not None
        episode = self.episode
        if episode.start is None or episode.body_camera is None or episode.points is None:
            raise ValueError("error_state_kf needs a start state, a camera and its points")
        self._points = episode.points
        self._body_camera = episode.body_camera
        self._last = None
        self._poses = []
        self.belief = self.start(episode.start)

    def start(self, declared: StartState) -> Belief:
        """The declared start, turned by the yaw error about the vertical through the body.
        The variance of the heading is added about the same axis."""
        r = multiply(from_rpy(0.0, 0.0, self._yaw_error), declared.pose.r)
        cov = zeros(DIM, DIM)
        for block, sigma in enumerate(self._sigmas):
            for i in range(3 * block, 3 * block + 3):
                cov[i][i] = sigma * sigma
        up = (r[6], r[7], r[8])  # the vertical in body axes
        for i in range(3):
            for j in range(3):
                cov[i][j] += self._sigma_yaw * self._sigma_yaw * up[i] * up[j]
        nav = NavState(r, declared.pose.t, declared.velocity)
        return Belief(InertialState(nav, ImuBias(), (0.0, 0.0, -self._gravity)), cov)

    def predict(self, step: Step) -> Belief:
        """The belief at the stamp of the step, before its camera frame."""
        assert self.belief is not None
        belief, last = self.belief, self._last
        for sample in step.imu or ():
            if last is not None:
                belief = propagate(belief, last, sample, self._noise)
            last = sample
        return belief

    def accepted(self, belief: Belief, features: tuple[Feature, ...]) -> list[Feature]:
        """The features that agree with the prior."""
        variance = self._camera.sigma_pixel * self._camera.sigma_pixel
        out: list[Feature] = []
        for f in features:
            found = self._error(belief.state, f)
            if found is None:
                continue
            if squared_distance(found[0], found[1], belief.cov, variance) <= self._gate:
                out.append(f)
        return out

    def correct(self, belief: Belief, features: list[Feature]) -> Update:
        weight = 1.0 / (self._camera.sigma_pixel * self._camera.sigma_pixel)

        def measure(x: InertialState) -> Information:
            info = Information(zeros(DIM, DIM), [0.0] * DIM)
            for f in features:
                found = self._error(x, f)
                if found is None:
                    continue
                r, h = found
                for i in range(_POSE):
                    info.b[i] += weight * (h[0][i] * r[0] + h[1][i] * r[1])
                    for j in range(_POSE):
                        info.lam[i][j] += weight * (h[0][i] * h[0][j] + h[1][i] * h[1][j])
            return info

        return iterated_update(belief, measure, self._iterations, self._tolerance)

    def _error(self, x: InertialState, f: Feature) -> tuple[Vector, Matrix] | None:
        if f.id is None:
            raise ValueError("error_state_kf needs features with ids")
        return pixel_error(self._camera, self._body_camera, x.nav, self._points[f.id], f)

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        if step.t == 0:
            self._begin()
        belief = self.predict(step)
        if step.imu:
            self._last = step.imu[-1]
        if step.features is not None:
            belief = self.correct(belief, self.accepted(belief, step.features)).belief
        self.belief = belief
        self._emit(step.t, belief, recorder)

    def _emit(self, t: int, belief: Belief, recorder: TraceRecorder | None) -> None:
        nav, cov = belief.state.nav, belief.cov
        pose = Pose(nav.p[0], nav.p[1], math.atan2(nav.r[3], nav.r[0]))
        self._poses.append(pose)
        if recorder is None:
            return
        # The heading changes by the vertical component of the rotation in world axes.
        up = (nav.r[6], nav.r[7], nav.r[8])
        yaw = 0.0
        for i in range(3):
            for j in range(3):
                yaw += up[i] * cov[i][j] * up[j]
        recorder.pose_estimated(
            t, pose, [math.sqrt(cov[3][3]), math.sqrt(cov[4][4]), math.sqrt(max(yaw, 0.0))]
        )
        recorder.pose3_estimated(t, compose(Pose3(nav.r, nav.p), self._body_camera))

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        return EstimateResult(poses=tuple(self._poses))
