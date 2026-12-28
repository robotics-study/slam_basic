"""Trace wire contract: field order, seq monotonicity, sorted maps, int/float bytes."""

import io
import json

from slam.core.trace import TraceRecorder, open_trace
from slam.core.types import (
    CameraConfig,
    Detection,
    Feature,
    ImuConfig,
    ImuSample,
    ImuTruth,
    LandmarkEstimate,
    LandmarkObs,
    LidarConfig,
    LoopClosure,
    Pose,
    Pose3,
    SensorConfig,
    Step,
    Twist,
)


def test_event_field_order_and_types() -> None:
    buf = io.StringIO()
    rec = TraceRecorder(buf)
    sensor = SensorConfig(type="beam", range_max=6.0, sigma_range=0.05, beams=90, fov_deg=180.0)
    rec.run_started("algo_x", "maps/scenarios/x.yaml", {"zeta": 1, "alpha": 2.5}, 42, sensor, None)
    rec.step_observed(Step(t=0, gt=Pose(1.0, 2.0, 0.5), odom=None, scan=[(0.5, 0.0)], obs=None))
    rec.pose_estimated(0, Pose(1.1, 2.1, 0.4), cov=[0.1, 0.1, 0.02])
    rec.run_finished({"rpe_rmse": 0.2, "ate_rmse": 0.1})
    rec.pose_estimated(1, Pose(1.0, 2.0, 0.0), cov=[0.1, 0.2, 0.02], rho=-0.5)

    lines = buf.getvalue().splitlines()
    assert len(lines) == 5
    assert lines.pop() == (
        '{"seq":4,"event":"pose_estimated","t":1,"pose":[1.0,2.0,0.0],"cov":[0.1,0.2,0.02],"rho":-0.5}'
    )
    events = [json.loads(line, object_pairs_hook=list) for line in lines]

    started = dict(events[0])
    keys = [k for k, _ in events[0]]
    # Fixed field order (the C++ recorder emits the identical order).
    assert keys == ["seq", "event", "algorithm", "scenario", "params", "seed", "sensor"]
    assert started["seq"] == 0 and started["event"] == "run_started"
    # params serialized sorted by key; int stays int on the wire.
    assert [k for k, _ in started["params"]] == ["alpha", "zeta"]
    assert started["seed"] == 42
    assert [k for k, _ in started["sensor"]] == [
        "type", "beams", "fov_deg", "range_max", "sigma_range"
    ]

    keys = [k for k, _ in events[1]]
    assert keys == ["seq", "event", "t", "gt", "scan"]  # odom omitted at t=0; seq increments
    step = dict(events[1])
    assert step["t"] == 0 and step["gt"] == [1.0, 2.0, 0.5] and step["scan"] == [[0.5, 0.0]]

    keys = [k for k, _ in events[2]]
    assert keys == ["seq", "event", "t", "pose", "cov"]
    pose_ev = dict(events[2])
    assert pose_ev["pose"] == [1.1, 2.1, 0.4] and pose_ev["cov"] == [0.1, 0.1, 0.02]

    keys = [k for k, _ in events[3]]
    assert keys == ["seq", "event", "metrics"]
    finished = dict(events[3])
    assert [k for k, _ in finished["metrics"]] == ["ate_rmse", "rpe_rmse"]  # sorted


def test_step_observed_landmark_fields(tmp_path) -> None:
    path = tmp_path / "t.jsonl"
    with open_trace(str(path)) as rec:
        rec.step_observed(
            Step(
                t=3,
                gt=Pose(0.0, 0.0, 0.0),
                odom=Twist(0.5, 0.0, 0.1),
                scan=None,
                obs=(LandmarkObs(id=2, bearing=0.3, range=2.5),),
            )
        )
        rec.landmarks_updated(3, [LandmarkEstimate(id=2, x=1.0, y=2.0)])
    lines = path.read_text(encoding="utf-8").splitlines()
    ev = json.loads(lines[0], object_pairs_hook=list)
    d = dict(ev)
    assert [k for k, _ in ev] == ["seq", "event", "t", "gt", "odom", "obs"]
    obs0 = dict(d["obs"][0])
    assert [k for k, _ in d["obs"][0]] == ["id", "bearing", "range"]
    assert obs0["id"] == 2 and obs0["bearing"] == 0.3 and obs0["range"] == 2.5
    # sx/sy omitted when absent; present order fixed.
    ev2 = json.loads(lines[1], object_pairs_hook=list)
    d2 = dict(ev2)
    assert [k for k, _ in ev2] == ["seq", "event", "t", "estimated"]
    assert [k for k, _ in d2["estimated"][0]] == ["id", "x", "y"]


def test_detections_and_loops_wire_format() -> None:
    # The C++ test pins the same bytes (up to 0.0 vs 0).
    buf = io.StringIO()
    rec = TraceRecorder(buf)
    sensor = SensorConfig(type="detections", range_max=6.5, sigma_range=0.05, sigma_bearing=0.03,
                          p_detect=0.9, false_rate=1.5)
    rec.run_started("x", "s.yaml", {}, 1, sensor, None)
    rec.step_observed(
        Step(t=2, gt=Pose(0.5, 0.5, 0.5), odom=None, scan=None, obs=None,
             detections=(Detection(0.25, 1.5), Detection(-0.5, 2.5)), detection_ids=(3, -1),
             loops=(LoopClosure(0, Twist(0.5, 0.25, 0.125)),), loop_inliers=(False,))
    )
    lines = buf.getvalue().splitlines()
    assert lines[0].endswith(
        '"sensor":{"type":"detections","range_max":6.5,"sigma_range":0.05,"sigma_bearing":0.03,'
        '"p_detect":0.9,"false_rate":1.5}}'
    )
    assert lines[1] == (
        '{"seq":1,"event":"step_observed","t":2,"gt":[0.5,0.5,0.5],'
        '"detections":[{"bearing":0.25,"range":1.5},{"bearing":-0.5,"range":2.5}],'
        '"detection_ids":[3,-1],"loops":[{"i":0,"d":[0.5,0.25,0.125]}],"loop_inliers":[false]}'
    )


def test_particle_ancestors_and_maps_wire_format() -> None:
    # The C++ test pins the same bytes (up to 0.0 vs 0).
    buf = io.StringIO()
    rec = TraceRecorder(buf)
    cloud = [(0.5, 1.5, 0.25, 0.5), (0.5, 1.5, 0.25, 0.5)]
    rec.particles_updated(1, cloud)
    rec.particles_updated(2, cloud, [0, 0])
    rec.particle_maps_updated(2, [[(4, 0.5, 2.5), (1, 0.5, 0.25)], []])
    assert buf.getvalue().splitlines() == [
        '{"seq":0,"event":"particles_updated","t":1,'
        '"particles":[[0.5,1.5,0.25,0.5],[0.5,1.5,0.25,0.5]]}',
        '{"seq":1,"event":"particles_updated","t":2,'
        '"particles":[[0.5,1.5,0.25,0.5],[0.5,1.5,0.25,0.5]],"ancestors":[0,0]}',
        '{"seq":2,"event":"particle_maps_updated","t":2,'
        '"maps":[[[4,0.5,2.5],[1,0.5,0.25]],[]]}',
    ]


def test_camera_wire_format() -> None:
    # The C++ test pins the same bytes (up to 0.0 vs 0).
    buf = io.StringIO()
    rec = TraceRecorder(buf)
    sensor = SensorConfig(type="landmarks", range_max=6.5, sigma_range=0.05, sigma_bearing=0.03)
    camera = CameraConfig(width=640, height=480, fx=420.5, fy=410.5, cx=320.5, cy=240.5,
                          depth_min=0.25, depth_max=7.5, sigma_pixel=1.5, p_detect=0.5,
                          p_outlier=0.25, false_rate=0.5, ids_given=False, baseline=0.125,
                          descriptor_flip=0.0625,
                          mount=(0.5, 0.25, 0.125, 0.5, 0.25, 0.125))
    rec.run_started("x", "s.yaml", {}, 1, sensor, None, camera, ((0.5, 1.5, 2.5),))
    # A half turn about z: quaternion (0, 0, 1, 0).
    turned = Pose3((-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0), (0.5, 1.5, 2.5))
    words = (0x1, 0xABCDEF01, 0, 0, 0, 0, 0, 0xFFFFFFFF)
    rec.step_observed(
        Step(t=0, gt=Pose(0.5, 0.5, 0.5), odom=None, scan=None, obs=None, gt3=turned,
             camera_gt=turned, features=(Feature(1.5, 2.5, id=3, u_right=0.5, descriptor=words),
                                         Feature(3.5, 4.5)), feature_ids=(3, -1))
    )
    rec.pose3_estimated(0, turned)
    rec.points_updated(0, {4: (0.5, 1.5, 2.5)})
    lines = buf.getvalue().replace(".0,", ",").replace(".0]", "]").splitlines()
    assert lines[0].endswith(
        '"camera":{"width":640,"height":480,"fx":420.5,"fy":410.5,"cx":320.5,"cy":240.5,'
        '"mount":[0.5,0.25,0.125,0.5,0.25,0.125],"depth_min":0.25,"depth_max":7.5,'
        '"sigma_pixel":1.5,"p_detect":0.5,"p_outlier":0.25,"false_rate":0.5,"ids":"hidden",'
        '"baseline":0.125,"descriptor_flip":0.0625},"points":[[0.5,1.5,2.5]]}'
    )
    pose = "[0.5,1.5,2.5,0,0,1,0]"
    descriptor = "00000001abcdef01" + "0" * 40 + "ffffffff"
    assert lines[1] == (
        f'{{"seq":1,"event":"step_observed","t":0,"gt":[0.5,0.5,0.5],"gt3":{pose},'
        f'"camera_gt":{pose},"features":[{{"u":1.5,"v":2.5,"id":3,"u_right":0.5,'
        f'"descriptor":"{descriptor}"}},{{"u":3.5,"v":4.5}}],"feature_ids":[3,-1]}}'
    )
    assert lines[2] == f'{{"seq":2,"event":"pose3_estimated","t":0,"pose3":{pose}}}'
    assert lines[3] == (
        '{"seq":3,"event":"points_updated","t":0,"points3":[{"id":4,"x":0.5,"y":1.5,"z":2.5}]}'
    )


def test_imu_wire_format() -> None:
    # The C++ test pins the same bytes (up to 0.0 vs 0).
    buf = io.StringIO()
    rec = TraceRecorder(buf)
    sensor = SensorConfig(type="landmarks", range_max=0.0, sigma_range=0.0, every=10)
    low, mid, high = (0.5, 1.5, 2.5), (3.5, 4.5, 5.5), (6.5, 7.5, 8.5)
    imu = ImuConfig(20, 0.5, 0.25, 0.125, 0.0625, low, mid, 9.5)
    rec.run_started("x", "s.yaml", {}, 1, sensor, None, tick=0.5, imu=imu)
    rec.step_observed(
        Step(t=0, gt=Pose(0.5, 0.5, 0.5), odom=None, scan=None, obs=None, stamp=0.5,
             imu=(ImuSample(0.25, low, mid),), imu_gt=ImuTruth(low, mid, high))
    )
    lines = buf.getvalue().replace(".0,", ",").splitlines()
    assert lines[0].endswith(
        '"sensor":{"type":"landmarks","range_max":0,"sigma_range":0,"every":10},"tick":0.5,'
        '"imu_config":{"per_tick":20,"sigma_gyro":0.5,"sigma_accel":0.25,"sigma_gyro_walk":0.125,'
        '"sigma_accel_walk":0.0625,"gyro_bias":[0.5,1.5,2.5],"accel_bias":[3.5,4.5,5.5],'
        '"gravity":9.5}}'
    )
    assert lines[1] == (
        '{"seq":1,"event":"step_observed","t":0,"gt":[0.5,0.5,0.5],"stamp":0.5,'
        '"imu":[[0.25,0.5,1.5,2.5,3.5,4.5,5.5]],'
        '"imu_gt":{"v":[0.5,1.5,2.5],"bg":[3.5,4.5,5.5],"ba":[6.5,7.5,8.5]}}'
    )


def test_lidar_wire_format() -> None:
    # The C++ test pins the same bytes (up to 0.0 vs 0).
    buf = io.StringIO()
    rec = TraceRecorder(buf)
    sensor = SensorConfig(type="landmarks", range_max=0.0, sigma_range=0.0)
    lidar = LidarConfig(2, 3, (-15.0, 15.0), 0.5, 12.5, 0.25, 0.125, every=2)
    rec.run_started("x", "s.yaml", {}, 1, sensor, None, tick=0.5, lidar=lidar)
    rec.step_observed(
        Step(t=2, gt=Pose(0.5, 0.5, 0.5), odom=None, scan=None, obs=None, stamp=1.5,
             cloud=(12, 0, 7))
    )
    lines = buf.getvalue().replace(".0,", ",").replace(".0]", "]").splitlines()
    assert lines[0].endswith(
        '"tick":0.5,"lidar_config":{"rings":2,"columns":3,"elevation_deg":[-15,15],'
        '"range_min":0.5,"range_max":12.5,"sigma_range":0.25,"resolution":0.125,'
        '"mount":[0,0,0,0,0,0],"every":2}}'
    )
    assert lines[1] == (
        '{"seq":1,"event":"step_observed","t":2,"gt":[0.5,0.5,0.5],"stamp":1.5,"cloud":[12,0,7]}'
    )
