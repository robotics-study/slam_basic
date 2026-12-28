"""One 64-bit number per scenario that pins every bit of its input stream.

FNV-1a over the IEEE-754 bytes of all values of all steps, then the 3D points, in the
order below. The C++
tests compute the same digest (tests/episode_digest.hpp), so equal constants in the two
suites mean bit-identical simulators.
"""

from __future__ import annotations

import struct
from collections.abc import Iterator

from slam.core.types import Episode, Pose3, Step


def _values(step: Step) -> Iterator[float]:
    yield from (step.t, step.gt.x, step.gt.y, step.gt.theta)
    if step.odom is not None:
        yield from (step.odom.dx, step.odom.dy, step.odom.dtheta)
    for point in step.scan or ():
        yield from point
    for o in step.obs or ():
        yield from (o.id, o.bearing, o.range)
    for detection, lm_id in zip(step.detections or (), step.detection_ids or (), strict=True):
        yield from (detection.bearing, detection.range, lm_id)
    for loop, correct in zip(step.loops or (), step.loop_inliers or (), strict=True):
        yield from (loop.i, loop.d.dx, loop.d.dy, loop.d.dtheta, correct)
    for pose in (step.gt3, step.camera_gt):
        yield from _pose3(pose)
    for f, true_id in zip(step.features or (), step.feature_ids or (), strict=True):
        yield from (f.u, f.v, -1 if f.id is None else f.id)
        yield -1 if f.u_right is None else f.u_right
        yield from f.descriptor or ()
        yield true_id
    if step.stamp is not None:
        yield step.stamp
    for sample in step.imu or ():
        yield from (sample.stamp, *sample.gyro, *sample.accel)
    if step.imu_gt is not None:
        yield from (*step.imu_gt.velocity, *step.imu_gt.gyro_bias, *step.imu_gt.accel_bias)
    yield from step.cloud or ()


def _pose3(pose: Pose3 | None) -> Iterator[float]:
    if pose is not None:
        yield from pose.r
        yield from pose.t


def _all_values(episode: Episode) -> Iterator[float]:
    for step in episode.steps:
        yield from _values(step)
    for point in episode.points or ():
        yield from point
    for descriptor in episode.descriptors or ():
        yield from descriptor


def episode_digest(episode: Episode) -> int:
    h = 0xCBF29CE484222325
    for value in _all_values(episode):
        for byte in struct.pack("<d", float(value)):
            h = ((h ^ byte) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h
