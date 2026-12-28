"""replay 의 표시 좌표 계약 — 한 번 조용히 깨졌던 것 (대칭 맵에서는 티가 안 난다).

래스터는 flipud + origin="lower" 로 그려진다: 셀 행 r(row 0 = 위)이 디스플레이 밴드
[h-1-r, h-r) 을 차지한다. 셀 중심에 있는 점은 자기 밴드에 착지해야 한다 — 이건 체인의
양쪽(래스터 방향과 to_display)을 모두 고정한다. 대칭 맵에서는 미러가 무해하지만 그 외엔
점이 벽을 뚫고 지나간 것처럼 보인다.
"""

from __future__ import annotations

import gzip
import json
import sys
from pathlib import Path

import matplotlib
import numpy as np
import pytest

matplotlib.use("Agg")  # 헤드리스 렌더 — 창 없음
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "viz"))

import replay  # noqa: E402

from slam.maps.occupancy_grid import OccupancyGrid2D  # noqa: E402


def _asymmetric_grid() -> OccupancyGrid2D:
    """row 0 = 위: 오른쪽 셀만 점유 — 두 축 모두 비대칭이라 미러는 숨을 데가 없다."""
    pixels = np.array([[255, 0], [255, 255]], dtype=np.uint16)
    return OccupancyGrid2D(pixels=pixels, resolution=1.0, origin=(0.0, 0.0))


def test_to_display_lands_on_own_cell_band() -> None:
    """cell_to_world 와 to_display 는 상호 역이다: 셀 (r,c) 중심의 점은 그 셀이 그려지는
    밴드 [h-1-r, h-r) 안에 착지한다."""
    grid = _asymmetric_grid()
    h = grid.height
    for r in range(h):
        for c in range(grid.width):
            u, v = replay.to_display(
                grid.cell_to_world(r, c), grid.origin, grid.resolution, h
            )
            assert u == pytest.approx(c + 0.5)
            assert v == pytest.approx(h - 1 - r + 0.5)


def test_raster_is_drawn_row_zero_on_top() -> None:
    """래스터의 방향 고정: row 0(세계 좌표의 위)이 화면 위쪽에 그려진다 — 점과 같은 프레임."""
    grid = _asymmetric_grid()
    scene = replay.Scene(grid=grid)
    fig, ax = plt.subplots(figsize=(2, 2), dpi=40)
    try:
        replay.draw(ax, scene, cutoff=0.0)
        img = ax.images[0]
        assert tuple(img.get_extent()) == (
            0.0, float(grid.width), 0.0, float(grid.height),
        )
        assert not ax.yaxis_inverted()  # y 는 위로 증가 — 점의 v 와 같은 방향
        assert np.array_equal(np.asarray(img.get_array()), np.flipud(grid.free_mask()))
    finally:
        plt.close(fig)


def test_particle_trajectories_follow_the_ancestors(tmp_path: Path) -> None:
    """마지막 particle들의 trajectory만 남고, 여럿이 공유하는 구간은 한 번만 나온다."""
    clouds = [
        replay.Cloud(0.0, [(0.0, 0.0, 0.0, 0.5), (0.0, 0.0, 0.0, 0.5)]),
        replay.Cloud(0.5, [(1.0, 0.0, 0.0, 0.5), (1.0, 1.0, 0.0, 0.5)]),
        replay.Cloud(1.0, [(2.0, 1.0, 0.0, 0.5), (2.0, 1.0, 0.0, 0.5)], [1, 1]),
    ]
    assert replay.trajectory_segments(clouds) == [
        ((1.0, 1.0), (2.0, 1.0)),
        ((0.0, 0.0), (1.0, 1.0)),
    ]
    assert replay.trajectory_segments([]) == []


def test_particle_maps_are_read_and_drawn(tmp_path: Path) -> None:
    scenario = Path(__file__).resolve().parents[2] / "maps/scenarios/office01_landmarks.yaml"
    cloud = [[1.0, 1.0, 0.0, 0.5], [1.0, 2.0, 0.0, 0.5]]
    events = [
        {"event": "run_started", "scenario": str(scenario), "algorithm": "fastslam_1"},
        {"event": "particles_updated", "t": 0, "particles": cloud},
        {"event": "particles_updated", "t": 1, "particles": cloud, "ancestors": [0, 0]},
        {"event": "particle_maps_updated", "t": 1, "maps": [[[0, 2.0, 3.0]], [[0, 2.5, 3.0]]]},
    ]
    trace = tmp_path / "t.jsonl"
    trace.write_text(
        "\n".join(json.dumps({"seq": k, **e}) for k, e in enumerate(events)), encoding="utf-8"
    )
    scene = replay.build_scene(str(trace))
    assert scene.clouds[1].ancestors == [0, 0]
    assert scene.particle_maps[0].maps == [[(2.0, 3.0)], [(2.5, 3.0)]]
    fig, ax = plt.subplots(figsize=(2, 2), dpi=40)
    try:
        replay.draw(ax, scene, cutoff=1.0)
        assert len(ax.lines) == 1  # 두 particle이 같은 부모에서 나와 구간이 하나다
    finally:
        plt.close(fig)


REPO = Path(__file__).resolve().parents[2]
PUBLISHED = REPO / "document" / "public" / "data" / "traces"


@pytest.mark.parametrize(
    "trace",
    ["histogram_filter/corridor01_back_and_forth", "grid_mapping/office01_tour",
     "ekf_slam/office01_landmarks", "particle_filter/corridor03_drift"],
)
def test_published_traces_render_in_every_output_mode(
    trace: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    source = tmp_path / "t.jsonl"
    source.write_bytes(gzip.decompress((PUBLISHED / f"{trace}.py.jsonl.gz").read_bytes()))
    monkeypatch.chdir(REPO)  # trace 안의 시나리오 경로는 저장소 기준이다
    monkeypatch.setattr(replay, "_TARGET_FRAMES", 2)
    monkeypatch.setattr(replay, "_HOLD_SECONDS", 0)
    monkeypatch.setattr(replay, "_DEFAULT_SNAPSHOTS", 1)
    monkeypatch.setattr(sys, "argv", [
        "replay", str(source), "--gif", str(tmp_path / "a.gif"),
        "--snapshots", str(tmp_path / "snaps"), "--save", str(tmp_path / "last.png"),
    ])
    replay.main()
    assert (tmp_path / "a.gif").read_bytes().startswith(b"GIF8")
    for png in (tmp_path / "snaps" / "frame_00.png", tmp_path / "last.png"):
        assert png.read_bytes().startswith(b"\x89PNG")


def test_detections_constraints_and_the_batch_trajectory_are_drawn(tmp_path: Path) -> None:
    pose = [1.0, 1.0, 0.0]
    events = [
        {"event": "run_started", "algorithm": "x",
         "scenario": str(REPO / "maps/scenarios/office01_landmarks.yaml")},
        {"event": "step_observed", "t": 0, "gt": pose,
         "detections": [{"bearing": 0.0, "range": 2.0}], "detection_ids": [-1]},
        {"event": "constraint_added", "i": 0, "j": 1, "d": pose},
        {"event": "constraint_added", "i": 0, "j": 1, "d": pose, "loop": True},
        {"event": "constraint_added", "i": 0, "j": 9, "d": pose},  # 아직 없는 노드
        {"event": "trajectory_found", "poses": [pose, [2.0, 1.0, 0.0]]},
    ]
    trace = tmp_path / "t.jsonl"
    trace.write_text(
        "\n".join(json.dumps({"seq": k, **e}) for k, e in enumerate(events)), encoding="utf-8"
    )
    scene = replay.build_scene(str(trace))
    assert scene.steps[0].points == [pytest.approx((3.0, 1.0))]
    fig, ax = plt.subplots(figsize=(2, 2), dpi=40)
    try:
        replay.draw(ax, scene, cutoff=1.0)
        assert sum(line.get_color() == replay._LOOP_COLOR for line in ax.lines) == 1
    finally:
        plt.close(fig)


def test_loop_closures_follow_the_iterate_and_its_weights(tmp_path: Path) -> None:
    """iterate마다 trajectory와 제약이 함께 옮겨 가고, weight가 작은 loop closure는 가늘어진다."""
    scenario = str(REPO / "maps/scenarios/office01_landmarks.yaml")
    a, b = [1.0, 1.0, 0.0], [2.0, 1.0, 0.0]
    events = [
        {"event": "run_started", "algorithm": "x", "scenario": scenario},
        {"event": "pose_estimated", "t": 0, "pose": a},
        {"event": "step_observed", "t": 1, "gt": b, "loops": [{"i": 0, "d": a}, {"i": 0, "d": b}],
         "loop_inliers": [True, False]},
        {"event": "pose_estimated", "t": 1, "pose": b},
        {"event": "constraint_added", "i": 0, "j": 1, "d": a, "loop": True},
        {"event": "constraint_added", "i": 0, "j": 1, "d": b, "loop": True},
        {"event": "trajectory_found", "poses": [a, b], "loop_weights": [1.0, 1.0]},
        {"event": "trajectory_found", "poses": [a, [3.0, 1.0, 0.0]], "loop_weights": [1.0, 0.1]},
    ]
    trace = tmp_path / "t.jsonl"
    trace.write_text(
        "\n".join(json.dumps({"seq": k, **e}) for k, e in enumerate(events)), encoding="utf-8"
    )
    scene = replay.build_scene(str(trace))
    assert [c.correct for c in scene.constraints] == [True, False]

    def loops_at(cutoff: float) -> list[tuple[str, float, float]]:
        fig, ax = plt.subplots(figsize=(2, 2), dpi=40)
        try:
            replay.draw(ax, scene, cutoff=cutoff)
            return [
                (str(line.get_color()), line.get_linewidth(), float(np.ptp(line.get_xdata())))
                for line in ax.lines if line.get_linestyle() == "--" and len(line.get_xdata()) == 2
                and line.get_color() in (replay._LOOP_COLOR, replay._WRONG_LOOP_COLOR)
            ]
        finally:
            plt.close(fig)

    res = scene.grid.resolution
    before = loops_at(5.5 / 7.0)  # 최적화 전에는 dead reckoning 위에 걸린다
    assert [(c, w) for c, w, _ in before] == [
        (replay._LOOP_COLOR, 1.6), (replay._WRONG_LOOP_COLOR, 1.6)
    ]
    after = loops_at(1.0)
    assert [(c, w) for c, w, _ in after] == [
        (replay._LOOP_COLOR, 1.6), (replay._WRONG_LOOP_COLOR, 0.7)
    ]
    assert before[0][2] == pytest.approx(1.0 / res) and after[0][2] == pytest.approx(2.0 / res)


def test_a_trace_without_run_started_is_rejected(tmp_path: Path) -> None:
    trace = tmp_path / "t.jsonl"
    trace.write_text('{"seq": 0, "event": "run_finished"}', encoding="utf-8")
    with pytest.raises(SystemExit, match="no run_started"):
        replay.build_scene(str(trace))


def _published_episode(
    scenario: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> replay.Scene:
    # A trace names its scenario relative to the repository root.
    monkeypatch.chdir(Path(__file__).resolve().parents[2])
    packed = PUBLISHED / "episode" / f"{scenario}.py.jsonl.gz"
    trace = tmp_path / "t.jsonl"
    trace.write_bytes(gzip.decompress(packed.read_bytes()))
    return replay.build_scene(str(trace))


def test_input_streams_show_wrong_loops_and_false_detections(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scene = _published_episode("loop01_ambiguous_places", tmp_path, monkeypatch)
    loops = [ok for step in scene.steps for _, ok in step.loops]
    # 마지막으로 false detection이 있는 스텝까지만 그린다.
    last = max(k for k, step in enumerate(scene.steps) if any(step.false))
    fig, ax = plt.subplots(figsize=(2, 2), dpi=40)
    try:
        replay.draw(ax, scene, cutoff=1.0)
        colors = [line.get_color() for line in ax.lines]
        assert colors.count(replay._LOOP_COLOR) == loops.count(True) > 0
        assert colors.count(replay._WRONG_LOOP_COLOR) == loops.count(False) > 0
        replay.draw(ax, scene, cutoff=scene.steps[last].order)
        red = matplotlib.colors.to_rgba(replay._FALSE_COLOR)
        drawn = [tuple(c.get_facecolor()[0]) == red for c in ax.collections if len(c.get_offsets())]
        assert drawn.count(True) == scene.steps[last].false.count(True)
    finally:
        plt.close(fig)


def test_camera_frames_and_3d_estimates_are_drawn(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scene = _published_episode("room03_two_views", tmp_path, monkeypatch)
    camera = scene.steps[0].camera
    assert camera is not None and scene.image_size == (640, 480)
    assert len(camera.pixels) == len(camera.true_ids) and len(scene.gt_points) == 360
    scene.camera_est = [(0.0, (2.6, 1.5)), (0.5, (2.8, 1.5))]
    scene.point_frames = [replay.PointFrame(0.0, [(1.0, 2.0), (3.0, 4.0)])]
    fig, ax = plt.subplots(figsize=(2, 2), dpi=40)
    try:
        replay.draw(ax, scene, cutoff=0.0 + scene.steps[0].order)
        (image,) = ax.child_axes
        (pixels,) = image.collections
        assert pixels.get_offsets().tolist() == [list(p) for p in camera.pixels]
        assert image.get_ylim() == (480, 0)  # v 는 아래로 커진다
    finally:
        plt.close(fig)


def test_3d_estimate_events_are_read(tmp_path: Path) -> None:
    events = [
        {"event": "run_started", "algorithm": "x",
         "scenario": str(REPO / "maps/scenarios/room03_two_views.yaml")},
        {"event": "pose3_estimated", "t": 0, "pose3": [1.0, 2.0, 0.5, 0.0, 0.0, 0.0, 1.0]},
        {"event": "points_updated", "t": 0, "points3": [{"id": 4, "x": 3.0, "y": 4.0, "z": 5.0}]},
    ]
    trace = tmp_path / "t.jsonl"
    trace.write_text(
        "\n".join(json.dumps({"seq": k, **e}) for k, e in enumerate(events)), encoding="utf-8"
    )
    scene = replay.build_scene(str(trace))
    assert scene.camera_est == [(0.5, (1.0, 2.0))]
    assert scene.point_frames == [replay.PointFrame(1.0, [(3.0, 4.0)])]


def test_imu_samples_are_drawn_and_the_last_frame_stays(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scene = _published_episode("room03_camera_imu", tmp_path, monkeypatch)
    fig, ax = plt.subplots(figsize=(2, 2), dpi=40)
    try:
        replay.draw(ax, scene, cutoff=scene.steps[3].order)  # the camera skips step 3
        image, gyro, accel = ax.child_axes
        frame = scene.steps[2].camera
        assert scene.steps[3].camera is None and frame is not None
        assert image.collections[0].get_offsets().tolist() == [list(p) for p in frame.pixels]
        assert len(gyro.lines) == len(accel.lines) == 3
        assert len(gyro.lines[0].get_xdata()) == 1 + 3 * 20
        assert accel.lines[2].get_ydata()[-1] == scene.steps[3].imu[-1][6]
        assert gyro.get_xlim() == (0.0, 20.0)  # the whole run
    finally:
        plt.close(fig)


def test_lidar_scans_are_drawn_on_the_walls(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scene = _published_episode("corridor04_lidar_degenerate", tmp_path, monkeypatch)
    assert not scene.steps[0].cloud
    cloud = scene.steps[1].cloud
    assert len(cloud) > 2000
    # The inner faces of the walls are at y = 0.25 and 2.75, the ceiling is at 2.7.
    assert min(p[1] for p in cloud) == pytest.approx(0.25, abs=0.1)
    assert max(p[1] for p in cloud) == pytest.approx(2.75, abs=0.1)
    assert max(p[2] for p in cloud) == pytest.approx(2.7, abs=0.1)
    fig, ax = plt.subplots(figsize=(2, 2), dpi=40)
    try:
        replay.draw(ax, scene, cutoff=scene.steps[1].order)
        assert len(cloud) in [len(c.get_offsets()) for c in ax.collections]
        # The corridor is too narrow for the IMU plots, so they stand below it.
        fig.canvas.draw()
        assert len(ax.child_axes) == 2
        assert all(p.get_window_extent().y1 < ax.get_window_extent().y0 for p in ax.child_axes)
    finally:
        plt.close(fig)
