"""The simulator — GT trajectory resampling, odometry noise, DDA raycast, landmark
observations. Part of the CONTRACT (core), not an algorithm: every beam scan and
landmark observation an estimator ever sees is produced here, bit-identically in
both languages, from the scenario's waypoints + seed (spec/data_formats.md).

Draw order (determinism contract): at each step t draw the OBSERVATION noise first
(beam: beams 0..beams-1 in order; landmarks: id ascending, range then bearing —
invisible landmarks consume no draws), THEN the odometry noise (ex, ey, etheta) for
the NEXT move. Step 0 has no arriving command so it carries no odom field and the
last step draws no odometry.

Landmark detections (sensor type "detections") share the landmark geometry but carry no
id, may miss a visible landmark and may include false detections; loop closures
(core/loops), camera features (core/camera) and IMU samples (core/imu) draw from their own
substreams. All of them consume nothing when switched off, and a sensor draws nothing in
the steps its `every` skips.

Beam raycast = Amanatides & Woo grid DDA on the fixed formulas below; a hit is the
distance to the first occupied cell's closed boundary, strictly below range_max,
else miss (no point). Landmark visibility: the segment GT-pose -> landmark must not
intersect any occupied cell square (geometry.segment_intersects_rect).
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import replace

from .camera import CameraSimulator, camera_pose
from .geometry import pose_minus, segment_intersects_rect, world_to_robot, wrap
from .imu import ImuSimulator
from .lidar import LidarSimulator
from .loops import LoopClosureSimulator
from .points import place_descriptors, place_points
from .rng import Rng
from .se3 import IDENTITY, from_degrees, lift
from .trajectory import Spline
from .types import (
    CameraConfig,
    Detection,
    Episode,
    ImuConfig,
    LandmarkObs,
    LidarConfig,
    LoopClosureConfig,
    Point,
    PointsConfig,
    Pose,
    Pose3,
    ScanGrid,
    SensorConfig,
    SplineConfig,
    StartState,
    Step,
    Twist,
    Vec3,
    Vec6,
    WorldConfig,
)
from .world import World

_AT_ORIGIN = Pose3(IDENTITY, (0.0, 0.0, 0.0))


def resample(path: list[Point], step_meters: float) -> list[Pose]:
    """Equal-arc resampling of the waypoint polyline (contract-exact).

    Points sit at arc lengths 0, s, 2s, ... while k*s < L (strictly less — a final
    point exactly on L is not duplicated), plus one last point at the polyline end
    when leftover length remains. Heading theta_k = atan2 of the segment from p_k to
    p_{k+1} (consecutive RESAMPLED points, so a corner's whole rotation lands in one
    step's dtheta); the final point keeps the previous heading."""
    seg_len: list[float] = []
    total = 0.0
    for k in range(len(path) - 1):
        dx = path[k + 1][0] - path[k][0]
        dy = path[k + 1][1] - path[k][1]
        seg_l = math.sqrt(dx * dx + dy * dy)
        seg_len.append(seg_l)
        total += seg_l

    points: list[Point] = []
    s = 0.0
    while s < total:
        points.append(_point_at_arc(path, seg_len, s))
        s += step_meters
    # The polyline end is always a point (its step may be shorter than the spacing).
    points.append((path[-1][0], path[-1][1]))

    poses: list[Pose] = []
    for k in range(len(points)):
        if k + 1 < len(points):
            theta = math.atan2(
                points[k + 1][1] - points[k][1], points[k + 1][0] - points[k][0]
            )
        else:
            theta = poses[-1].theta if poses else 0.0  # final point keeps the previous heading
        poses.append(Pose(points[k][0], points[k][1], theta))
    return poses


def _point_at_arc(path: list[Point], seg_len: list[float], s: float) -> Point:
    """The polyline point at arc length s (fixed walk: first segment whose remaining
    length covers the remainder, linear interpolation on it)."""
    acc = 0.0
    for k, seg_l in enumerate(seg_len):
        if s - acc <= seg_l:
            frac = (s - acc) / seg_l
            ax, ay = path[k]
            bx, by = path[k + 1]
            return (ax + frac * (bx - ax), ay + frac * (by - ay))
        acc += seg_l
    # s >= total: the polyline end.
    return path[-1]


def raycast(grid: ScanGrid, x: float, y: float, phi: float, range_max: float) -> float | None:
    """DDA ray from (x, y) at angle phi over the grid; returns the distance to the
    first occupied cell's closed boundary (< range_max) or None for a miss.

    Fixed formulas (both languages compute identically): with cdx = cos(phi),
    sdy = sin(phi), the axis step is sign(cdx)/sign(sdy); tMax starts at the ray
    parameter of the next grid-line crossing in that direction and advances by
    res/|cos| (res/|sin|). An axis never steps when its cosine is 0 (tMax = inf).
    A tie (tMaxX == tMaxY) takes the Y step. Starting inside an occupied cell hits
    at distance 0; leaving the grid bounds misses."""
    cdx = math.cos(phi)
    sdy = math.sin(phi)
    r, c = grid.world_to_cell(x, y)
    if not grid.in_bounds(r, c):
        return None
    if grid.occupied(r, c):
        return 0.0
    ox, oy = grid.origin
    res = grid.resolution
    h = grid.height

    inf = float("inf")
    if cdx > 0.0:
        step_x = 1
        t_max_x = (ox + (c + 1) * res - x) / cdx
    elif cdx < 0.0:
        step_x = -1
        t_max_x = (ox + c * res - x) / cdx
    else:
        step_x = 0
        t_max_x = inf
    if sdy > 0.0:
        step_y = -1  # world y grows DOWNWARD in row index
        # Row r's TOP edge is at oy + (h - r) * res (row 0 is the top image row).
        t_max_y = (oy + (h - r) * res - y) / sdy
    elif sdy < 0.0:
        step_y = 1
        # Row r's BOTTOM edge is at oy + (h - 1 - r) * res.
        t_max_y = (oy + (h - 1 - r) * res - y) / sdy
    else:
        step_y = 0
        t_max_y = inf

    delta_x = res / abs(cdx) if cdx != 0.0 else inf
    delta_y = res / abs(sdy) if sdy != 0.0 else inf

    while True:
        if t_max_x < t_max_y:
            hit_t = t_max_x
            if hit_t >= range_max:
                return None
            c += step_x
            t_max_x += delta_x
        else:
            hit_t = t_max_y
            if hit_t >= range_max:
                return None
            r += step_y
            t_max_y += delta_y
        if not grid.in_bounds(r, c):
            return None
        if grid.occupied(r, c):
            return hit_t


def landmark_visible(grid: ScanGrid, from_pt: Point, lm: Point) -> bool:
    """True iff the segment from_pt -> lm crosses NO occupied cell square (the
    contract's visibility predicate; bbox-rejected cells are skipped exactly)."""
    min_x = min(from_pt[0], lm[0])
    max_x = max(from_pt[0], lm[0])
    min_y = min(from_pt[1], lm[1])
    max_y = max(from_pt[1], lm[1])
    ox, oy = grid.origin
    res = grid.resolution
    h = grid.height
    w = grid.width
    for r in range(h):
        y_lo = oy + (h - 1 - r) * res
        y_hi = oy + (h - r) * res
        if y_lo > max_y or y_hi < min_y:
            continue
        for c in range(w):
            x_lo = ox + c * res
            x_hi = ox + (c + 1) * res
            if x_lo > max_x or x_hi < min_x:
                continue
            if grid.occupied(r, c) and segment_intersects_rect(
                from_pt, lm, (x_lo, y_lo, x_hi, y_hi)
            ):
                return False
    return True


def _observe(
    rng: Rng,
    grid: ScanGrid,
    t: int,
    gt: Pose,
    odom: Twist | None,
    sensor: SensorConfig,
    landmarks: tuple[Point, ...] | None,
) -> Step:
    """One step with its observation, drawn in contract order (see module docstring)."""
    if t % sensor.every != 0:
        return Step(t=t, gt=gt, odom=odom, scan=None, obs=None)
    if sensor.type == "beam":
        beams = sensor.beams
        assert beams is not None and sensor.fov_deg is not None
        fov = math.radians(sensor.fov_deg)
        half = fov / 2.0
        step_a = fov / (beams - 1)
        scan: list[Point] = []
        for i in range(beams):
            phi = gt.theta - half + float(i) * step_a
            r_hit = raycast(grid, gt.x, gt.y, phi, sensor.range_max)
            if r_hit is None:
                continue  # miss emits no point
            r_noisy = r_hit + rng.gaussian(0.0, sensor.sigma_range)
            e = (gt.x + math.cos(phi) * r_noisy, gt.y + math.sin(phi) * r_noisy)
            scan.append(world_to_robot(e, gt))
        return Step(t=t, gt=gt, odom=odom, scan=tuple(scan), obs=None)
    assert sensor.type in ("landmarks", "detections") and landmarks is not None
    obs = _observe_landmarks(rng, grid, gt, sensor, landmarks)
    if sensor.type == "landmarks":
        return Step(t=t, gt=gt, odom=odom, scan=None, obs=tuple(obs))
    labeled = _drop_ids(rng, sensor, obs)
    return Step(
        t=t,
        gt=gt,
        odom=odom,
        scan=None,
        obs=None,
        detections=tuple(detection for detection, _ in labeled),
        detection_ids=tuple(lm_id for _, lm_id in labeled),
    )


def _observe_landmarks(
    rng: Rng, grid: ScanGrid, gt: Pose, sensor: SensorConfig, landmarks: tuple[Point, ...]
) -> list[LandmarkObs]:
    """Visible landmarks in id order: detection draw, then range noise, then bearing noise."""
    assert sensor.sigma_bearing is not None
    p_detect = 1.0 if sensor.p_detect is None else sensor.p_detect
    obs: list[LandmarkObs] = []
    for lm_id, lm in enumerate(landmarks):
        dx = lm[0] - gt.x
        dy = lm[1] - gt.y
        dist = math.sqrt(dx * dx + dy * dy)
        if dist > sensor.range_max or not landmark_visible(grid, (gt.x, gt.y), lm):
            continue
        if not rng.bernoulli(p_detect):
            continue
        r_noisy = dist + rng.gaussian(0.0, sensor.sigma_range)
        bearing_exact = wrap(math.atan2(dy, dx) - gt.theta)
        b_noisy = wrap(bearing_exact + rng.gaussian(0.0, sensor.sigma_bearing))
        obs.append(LandmarkObs(id=lm_id, bearing=b_noisy, range=r_noisy))
    return obs


def _drop_ids(
    rng: Rng, sensor: SensorConfig, obs: list[LandmarkObs]
) -> list[tuple[Detection, int]]:
    """Turn identified observations into detections: add false ones (id -1), then shuffle,
    since the list order would otherwise reveal the ids."""
    labeled = [(Detection(o.bearing, o.range), o.id) for o in obs]
    for _ in range(rng.poisson(0.0 if sensor.false_rate is None else sensor.false_rate)):
        bearing = -math.pi + 2.0 * math.pi * rng.uniform01()
        labeled.append((Detection(bearing, sensor.range_max * rng.uniform01()), -1))
    rng.shuffle(labeled)
    return labeled


def _start_state(body: Pose3, trajectory: Spline) -> StartState:
    first = trajectory.state(0.0)
    return StartState(body, first.velocity, first.angular_rate)


def _hidden_by(grid: ScanGrid) -> Callable[[Vec3, Vec3], bool]:
    """Occlusion by the grid's walls, taken as prisms of unbounded height."""

    def blocked(eye: Vec3, point: Vec3) -> bool:
        dx = point[0] - eye[0]
        dy = point[1] - eye[1]
        dist = math.sqrt(dx * dx + dy * dy)
        return raycast(grid, eye[0], eye[1], math.atan2(dy, dx), dist) is not None

    return blocked


def build_episode(
    grid: ScanGrid,
    path: list[Point],
    step_meters: float,
    sensor: SensorConfig,
    landmarks: tuple[Point, ...] | None,
    sigma_xy: float,
    sigma_theta: float,
    seed: int,
    loops: LoopClosureConfig | None = None,
    camera: CameraConfig | None = None,
    points: PointsConfig | None = None,
    poses3: tuple[Vec6, ...] | None = None,
    spline: SplineConfig | None = None,
    imu: ImuConfig | None = None,
    world: WorldConfig | None = None,
    lidar: LidarConfig | None = None,
) -> Episode:
    """Assemble the full Step stream from a scenario (see maps/loader.Scenario):
    resample GT poses, then per step draw observation noise first and odometry
    noise for the NEXT move second; Step(t).odom is the command that arrived at t.

    `poses3` lists one SE(3) body pose per step and then replaces path/step_meters; so does
    `spline`, which also gives every step a time."""
    trajectory = None if spline is None else Spline(spline)
    if trajectory is not None:
        poses = [trajectory.planar_pose(trajectory.stamp(t)) for t in range(trajectory.steps)]
        bodies = [trajectory.pose(trajectory.stamp(t)) for t in range(trajectory.steps)]
    elif poses3 is not None:
        poses = [Pose(p[0], p[1], wrap(math.radians(p[5]))) for p in poses3]
        bodies = [from_degrees(p) for p in poses3]
    else:
        poses = resample(path, step_meters)
        bodies = [lift(p) for p in poses]
    imu_sim = None
    if imu is not None:
        if trajectory is None:
            raise ValueError("an imu needs a spline trajectory")
        imu_sim = ImuSimulator(imu, trajectory, seed)
    surfaces = None if world is None else World(world)
    lidar_sim = None
    if lidar is not None:
        if trajectory is None or surfaces is None:
            raise ValueError("a lidar needs a spline trajectory and a world")
        lidar_sim = LidarSimulator(lidar, surfaces, trajectory, seed)
    rng = Rng(seed)
    loop_sim = None if loops is None else LoopClosureSimulator(loops, poses, seed)
    points3 = None if points is None else place_points(points, grid, seed)
    descriptors = None
    camera_sim = None
    if camera is not None:
        if points3 is None:
            raise ValueError("a camera needs points to look at")
        if camera.descriptor_flip is not None:
            descriptors = place_descriptors(len(points3), seed)
        blocked = _hidden_by(grid) if surfaces is None else surfaces.blocked
        camera_sim = CameraSimulator(camera, points3, descriptors, blocked, seed)
    steps: list[Step] = []
    u_arriving: Twist | None = None
    last = len(poses) - 1
    for t in range(len(poses)):
        step = _observe(rng, grid, t, poses[t], u_arriving, sensor, landmarks)
        if poses3 is not None or trajectory is not None:
            step = replace(step, gt3=bodies[t])
        if trajectory is not None:
            step = replace(step, stamp=trajectory.stamp(t))
        if imu_sim is not None:
            samples, imu_gt = imu_sim.at(t)
            step = replace(step, imu=samples, imu_gt=imu_gt)
        if lidar_sim is not None:
            step = replace(step, cloud=lidar_sim.at(t))
        if camera is not None and camera_sim is not None and t % camera.every == 0:
            eye = camera_pose(bodies[t], camera)
            features, feature_ids = camera_sim.observe(eye)
            step = replace(step, features=features, feature_ids=feature_ids, camera_gt=eye)
        if loop_sim is not None:
            closures, inliers = loop_sim.at(t)
            step = replace(step, loops=closures, loop_inliers=inliers)
        steps.append(step)
        if t < last:
            u_exact = pose_minus(poses[t], poses[t + 1])
            ex = rng.gaussian(0.0, sigma_xy)
            ey = rng.gaussian(0.0, sigma_xy)
            etheta = rng.gaussian(0.0, sigma_theta)
            u_arriving = Twist(u_exact.dx + ex, u_exact.dy + ey, wrap(u_exact.dtheta + etheta))
    return Episode(
        steps=tuple(steps),
        landmarks=landmarks,
        grid=grid,
        points=points3,
        descriptors=descriptors,
        start=None if trajectory is None else _start_state(bodies[0], trajectory),
        body_camera=None if camera is None else camera_pose(_AT_ORIGIN, camera),
        tick=None if trajectory is None else trajectory.tick,
        lidar=lidar,
    )
