"""Step-by-step trace recorder — the contract for visualization.

Mirrors the C++ `core/trace.hpp`. Emits JSON Lines per `spec/trace_schema.json`.
`seq` starts at 0 and increments per event; both languages serialize each event's
fields in exactly the order documented there, so parsed traces match field-for-field
across languages. A SLAM trace carries NO wall-clock time: replay is driven purely
by `seq` order. An event carries the step number `t` and, in spline scenarios, the
simulated time `stamp` of the step.

The demo driver emits `run_started` (the one event the estimator cannot emit — it
knows neither its scenario path nor its seed) and, through the base Estimator.run
loop, every `step_observed` (the input side: ground-truth pose, noisy odometry,
observation). The ESTIMATOR emits only estimation events (`pose_estimated`,
`belief_updated`, `particles_updated`, `particle_maps_updated`, `landmarks_updated`,
`map_updated`, `constraint_added`, `trajectory_found`) at the same `t`. Floats are compared parsed,
not byte-wise (Python 5.0 vs C++ 5 is the same value); ints stay ints on both sides.

A null recorder must cost nothing on the hot path: callers guard every emit with
``if recorder is not None`` so a None recorder never runs any of this code.
"""

from __future__ import annotations

import json
from collections.abc import Mapping, Sequence
from types import TracebackType
from typing import TextIO

from .params import ParamValue
from .se3 import to_quaternion
from .types import (
    CameraConfig,
    Descriptor,
    Feature,
    ImuConfig,
    ImuSample,
    ImuTruth,
    LandmarkEstimate,
    LidarConfig,
    Pose,
    Pose3,
    SensorConfig,
    Step,
    Twist,
    Vec3,
)


def _pose3(p: Pose3) -> list[float]:
    """[x, y, z, qx, qy, qz, qw]"""
    return [*p.t, *to_quaternion(p.r)]


def _hex(descriptor: Descriptor) -> str:
    return "".join(f"{word:08x}" for word in descriptor)


def _feature(f: Feature) -> dict[str, object]:
    entry: dict[str, object] = {"u": f.u, "v": f.v}
    if f.id is not None:
        entry["id"] = f.id
    if f.u_right is not None:
        entry["u_right"] = f.u_right
    if f.descriptor is not None:
        entry["descriptor"] = _hex(f.descriptor)
    return entry


def _camera(c: CameraConfig) -> dict[str, object]:
    """The scenario's camera block with its defaults filled in, in the spec's key order."""
    fields: dict[str, object] = {
        "width": c.width, "height": c.height, "fx": c.fx, "fy": c.fy, "cx": c.cx, "cy": c.cy,
        "mount": list(c.mount), "depth_min": c.depth_min, "depth_max": c.depth_max,
        "sigma_pixel": c.sigma_pixel, "p_detect": c.p_detect, "p_outlier": c.p_outlier,
        "false_rate": c.false_rate, "ids": "given" if c.ids_given else "hidden",
    }
    if c.baseline is not None:
        fields["baseline"] = c.baseline
    if c.descriptor_flip is not None:
        fields["descriptor_flip"] = c.descriptor_flip
    if c.every != 1:
        fields["every"] = c.every
    return fields


def _imu(c: ImuConfig) -> dict[str, object]:
    """The scenario's imu block with its defaults filled in, in the spec's key order."""
    return {
        "per_tick": c.per_tick, "sigma_gyro": c.sigma_gyro, "sigma_accel": c.sigma_accel,
        "sigma_gyro_walk": c.sigma_gyro_walk, "sigma_accel_walk": c.sigma_accel_walk,
        "gyro_bias": list(c.gyro_bias), "accel_bias": list(c.accel_bias), "gravity": c.gravity,
    }


def _lidar(c: LidarConfig) -> dict[str, object]:
    """The scenario's lidar block with its defaults filled in, in the spec's key order."""
    return {
        "rings": c.rings, "columns": c.columns, "elevation_deg": list(c.elevation_deg),
        "range_min": c.range_min, "range_max": c.range_max, "sigma_range": c.sigma_range,
        "resolution": c.resolution, "mount": list(c.mount), "every": c.every,
    }


def _imu_sample(s: ImuSample) -> list[float]:
    """[stamp, gx, gy, gz, ax, ay, az]"""
    return [s.stamp, *s.gyro, *s.accel]


def _imu_truth(gt: ImuTruth) -> dict[str, object]:
    return {"v": list(gt.velocity), "bg": list(gt.gyro_bias), "ba": list(gt.accel_bias)}


class TraceRecorder:
    def __init__(self, out: TextIO, owns: bool = False) -> None:
        self._out = out
        self._owns = owns
        self._seq = 0

    def __enter__(self) -> TraceRecorder:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        self.close()

    def close(self) -> None:
        # The C++ recorder writes through an ostream the caller owns; Python mirrors
        # that: open_trace() owns its file and closes it, a buffer-backed recorder
        # just flushes.
        self._out.flush()
        if self._owns:
            self._out.close()

    def _emit(self, event: str, fields: dict[str, object]) -> None:
        record: dict[str, object] = {"seq": self._seq}
        record["event"] = event
        record.update(fields)
        self._out.write(json.dumps(record, separators=(",", ":")) + "\n")
        self._seq += 1

    # --- events -----------------------------------------------------------
    def run_started(
        self,
        algorithm: str,
        scenario: str,
        params: Mapping[str, ParamValue],
        seed: int,
        sensor: SensorConfig,
        landmarks: Sequence[tuple[float, float]] | None,
        camera: CameraConfig | None = None,
        points: Sequence[Vec3] | None = None,
        tick: float | None = None,
        imu: ImuConfig | None = None,
        lidar: LidarConfig | None = None,
    ) -> None:
        # params is serialized with keys sorted so the Python and C++ recorders
        # (std::map iterates sorted) emit identical field order. The sensor block
        # keeps the scenario yaml's fixed field order (type, beams, fov_deg,
        # range_max, sigma_range, sigma_bearing, p_detect, false_rate, every — optional
        # keys omitted). `tick` is set by spline scenarios, whose steps have a time.
        sensor_fields: dict[str, object] = {"type": sensor.type}
        if sensor.beams is not None:
            sensor_fields["beams"] = sensor.beams
        if sensor.fov_deg is not None:
            sensor_fields["fov_deg"] = sensor.fov_deg
        sensor_fields["range_max"] = sensor.range_max
        sensor_fields["sigma_range"] = sensor.sigma_range
        if sensor.sigma_bearing is not None:
            sensor_fields["sigma_bearing"] = sensor.sigma_bearing
        if sensor.p_detect is not None:
            sensor_fields["p_detect"] = sensor.p_detect
        if sensor.false_rate is not None:
            sensor_fields["false_rate"] = sensor.false_rate
        if sensor.every != 1:
            sensor_fields["every"] = sensor.every
        fields: dict[str, object] = {
            "algorithm": algorithm,
            "scenario": scenario,
            "params": dict(sorted(params.items())),
            "seed": seed,
            "sensor": sensor_fields,
        }
        if landmarks is not None:
            fields["landmarks"] = [[p[0], p[1]] for p in landmarks]
        if camera is not None:
            fields["camera"] = _camera(camera)
        if points is not None:
            fields["points"] = [list(p) for p in points]
        if tick is not None:
            fields["tick"] = tick
        if imu is not None:
            fields["imu_config"] = _imu(imu)
        if lidar is not None:
            fields["lidar_config"] = _lidar(lidar)
        self._emit("run_started", fields)

    def step_observed(self, step: Step) -> None:
        # One input step: the ground-truth pose (visualization + metrics only), the
        # noisy odometry command that ARRIVED at t (omitted on step 0 — no move
        # arrived there), and the observation: beam-scan endpoints in the ROBOT
        # frame (replay restores world points with the gt pose) or landmark
        # observations sorted by id. Detections and loop closures travel with their
        # ground truth in parallel lists (detection_ids, loop_inliers), and so do
        # camera features (feature_ids, camera_gt) and IMU samples (imu_gt).
        fields: dict[str, object] = {
            "t": step.t,
            "gt": [step.gt.x, step.gt.y, step.gt.theta],
        }
        if step.odom is not None:
            fields["odom"] = [step.odom.dx, step.odom.dy, step.odom.dtheta]
        if step.scan is not None:
            fields["scan"] = [[p[0], p[1]] for p in step.scan]
        if step.obs is not None:
            fields["obs"] = [
                {"id": o.id, "bearing": o.bearing, "range": o.range} for o in step.obs
            ]
        if step.detections is not None and step.detection_ids is not None:
            fields["detections"] = [
                {"bearing": d.bearing, "range": d.range} for d in step.detections
            ]
            fields["detection_ids"] = list(step.detection_ids)
        if step.loops is not None and step.loop_inliers is not None:
            fields["loops"] = [
                {"i": c.i, "d": [c.d.dx, c.d.dy, c.d.dtheta]} for c in step.loops
            ]
            fields["loop_inliers"] = list(step.loop_inliers)
        if step.gt3 is not None:
            fields["gt3"] = _pose3(step.gt3)
        if step.features is not None and step.feature_ids is not None:
            assert step.camera_gt is not None
            fields["camera_gt"] = _pose3(step.camera_gt)
            fields["features"] = [_feature(f) for f in step.features]
            fields["feature_ids"] = list(step.feature_ids)
        if step.stamp is not None:
            fields["stamp"] = step.stamp
        if step.imu is not None and step.imu_gt is not None:
            fields["imu"] = [_imu_sample(s) for s in step.imu]
            fields["imu_gt"] = _imu_truth(step.imu_gt)
        if step.cloud is not None:
            fields["cloud"] = list(step.cloud)
        self._emit("step_observed", fields)

    def pose_estimated(
        self, t: int, pose: Pose, cov: Sequence[float] | None = None, rho: float | None = None
    ) -> None:
        # The estimator's own pose belief at step t; `cov` is the diagonal standard
        # deviation triple [sx, sy, stheta] (filter families only — replay draws the
        # error ellipse from it), `rho` the correlation of x and y, which tilts it.
        fields: dict[str, object] = {"t": t, "pose": [pose.x, pose.y, pose.theta]}
        if cov is not None:
            fields["cov"] = list(cov)
        if rho is not None:
            fields["rho"] = rho
        self._emit("pose_estimated", fields)

    def belief_updated(self, t: int, cells: Sequence[tuple[int, int, float]]) -> None:
        # Histogram-filter belief: EVERY cell as [row, col, p] in row-major order
        # (p = probability the cell is occupied).
        self._emit(
            "belief_updated",
            {"t": t, "cells": [[int(r), int(c), p] for (r, c, p) in cells]},
        )

    def particles_updated(
        self,
        t: int,
        particles: Sequence[tuple[float, float, float, float]],
        ancestors: Sequence[int] | None = None,
    ) -> None:
        # Particle cloud after this step's update/resampling: [x, y, theta, w] per
        # particle (w = normalized weight; uniform right after resampling). `ancestors`
        # is given only by filters that estimate trajectories, in steps that resampled:
        # entry i is the index of particle i's parent in the previous particle set.
        fields: dict[str, object] = {
            "t": t, "particles": [[p[0], p[1], p[2], p[3]] for p in particles],
        }
        if ancestors is not None:
            fields["ancestors"] = list(ancestors)
        self._emit("particles_updated", fields)

    def particle_maps_updated(
        self, t: int, maps: Sequence[Sequence[tuple[int, float, float]]]
    ) -> None:
        # The landmark map of every particle, in the order of particles_updated:
        # [id, x, y] per landmark of that particle.
        self._emit(
            "particle_maps_updated",
            {"t": t, "maps": [[[lm[0], lm[1], lm[2]] for lm in m] for m in maps]},
        )

    def landmarks_updated(
        self, t: int, estimated: Sequence[LandmarkEstimate]
    ) -> None:
        # Current landmark estimates (id = the scenario list order it tracks).
        entries: list[dict[str, object]] = []
        for e in estimated:
            entry: dict[str, object] = {"id": e.id, "x": e.x, "y": e.y}
            if e.sx is not None:
                entry["sx"] = e.sx
            if e.sy is not None:
                entry["sy"] = e.sy
            entries.append(entry)
        self._emit("landmarks_updated", {"t": t, "estimated": entries})

    def pose3_estimated(self, t: int, pose: Pose3) -> None:
        # The estimated camera pose T_world_camera at step t; T_world_body from a LiDAR alone.
        self._emit("pose3_estimated", {"t": t, "pose3": _pose3(pose)})

    def points_updated(self, t: int, points: Mapping[int, Vec3]) -> None:
        # Current estimates of 3D points, keyed by point id.
        entries = [{"id": i, "x": p[0], "y": p[1], "z": p[2]} for i, p in points.items()]
        self._emit("points_updated", {"t": t, "points3": entries})

    def map_updated(self, t: int, cells: Sequence[tuple[int, int, float]]) -> None:
        # Log-odds map growth: ONLY cells whose log-odds changed since the previous
        # emission, as [row, col, l] (sparse by construction).
        self._emit(
            "map_updated",
            {"t": t, "cells": [[int(r), int(c), lo] for (r, c, lo) in cells]},
        )

    def constraint_added(
        self, i: int, j: int, d: Twist, is_loop: bool | None = None
    ) -> None:
        # Graph branch: a pose-pose constraint between trajectory nodes i and j —
        # the observed relative pose `d` in node i's frame. `loop` marks a loop
        # closure (a re-observation of a NON-adjacent node); omitted on odometry edges.
        fields: dict[str, object] = {
            "i": i,
            "j": j,
            "d": [d.dx, d.dy, d.dtheta],
        }
        if is_loop is not None:
            fields["loop"] = is_loop
        self._emit("constraint_added", fields)

    def trajectory_found(
        self, poses: Sequence[Pose], loop_weights: Sequence[float] | None = None
    ) -> None:
        # Batch (graph_based) trajectory: index == step t. An iterative back end emits one
        # per iterate, the initial guess first; the last one is the result. `loop_weights`
        # (robust back ends only) holds the weight of each loop closure in this iterate, in
        # the order of the constraint_added events that carry `loop`.
        fields: dict[str, object] = {"poses": [[p.x, p.y, p.theta] for p in poses]}
        if loop_weights is not None:
            fields["loop_weights"] = list(loop_weights)
        self._emit("trajectory_found", fields)

    def run_finished(self, metrics: Mapping[str, float]) -> None:
        # metrics keys are sorted for byte-identical cross-language output.
        self._emit("run_finished", {"metrics": dict(sorted(metrics.items()))})


def open_trace(path: str) -> TraceRecorder:
    """Open ``path`` for writing and return a recorder that owns the file."""
    return TraceRecorder(open(path, "w", encoding="utf-8"), owns=True)
