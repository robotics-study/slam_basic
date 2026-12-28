"""The reprojection error of one image point as a residual of the camera pose and the point.

The cost of visual estimation is a sum of these terms. Holding the points fixed gives the
pose of one camera, holding the poses fixed gives triangulation, and freeing both gives
bundle adjustment (Triggs et al., Bundle Adjustment - A Modern Synthesis, 2000). A stereo
observation adds the column in the right image, which is what makes the scale observable.
Errors are measured minus predicted. C++ mirror: core/reprojection.hpp.
"""

from __future__ import annotations

from .camera import disparity, pose_row, project, projection_jacobian
from .factors import diagonal, to_pose3
from .least_squares import Matrix, Residual, Variable, Vector
from .se3 import act_inverse, rotate
from .types import CameraConfig, Vec3

# Depth used for a point exactly in the plane of the camera center. The error is then huge
# but finite, and the solver rejects the step that led there.
_TINY_DEPTH = 1e-9


def point3_variable(point: Vec3, fixed: bool = False) -> Variable:
    return Variable([*point], 3, fixed=fixed)


def to_vec3(value: Vector) -> Vec3:
    return (value[0], value[1], value[2])


def predict_pixel(camera: CameraConfig, p: Vec3, stereo: bool) -> Vector:
    """(u, v) of a point in the camera frame, followed by u_right for a stereo pair."""
    u, v = project(camera, p)
    return [u, v, u - disparity(camera, p[2])] if stereo else [u, v]


def reprojection_residual(
    pose_key: int, point_key: int, camera: CameraConfig, pixel: Vector, sigma: float = 1.0
) -> Residual:
    """`pixel` is (u, v), or (u, v, u_right) for a stereo observation. The variables are
    T_world_camera (pose3_variable) and the world point (point3_variable). `sigma` is the
    standard deviation of every component."""
    stereo = len(pixel) == 3

    def evaluate(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        pose, point = to_pose3(values[0]), to_vec3(values[1])
        x, y, z = act_inverse(pose, point)
        p = (x, y, z if z != 0.0 else _TINY_DEPTH)
        seen = predict_pixel(camera, p, stereo)
        rows = projection_jacobian(camera, p)
        if stereo:
            a, b, c = rows[0]
            rows.append([a, b, c + disparity(camera, p[2]) / p[2]])
        error = [pixel[k] - seen[k] for k in range(len(pixel))]
        by_pose = [[-x for x in pose_row(row, p)] for row in rows]
        by_point = [list(rotate(pose.r, (-a, -b, -c))) for a, b, c in rows]
        return error, [by_pose, by_point]

    w = 1.0 / (sigma * sigma)
    return Residual((pose_key, point_key), diagonal(*[w] * len(pixel)), evaluate)
