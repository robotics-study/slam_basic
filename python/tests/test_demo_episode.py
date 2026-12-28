"""The demo scaffolding: input streams as traces, parameter injection, capability check."""

import gzip
import json
import sys
from pathlib import Path
from typing import ClassVar

import pytest
from conftest import REPO_ROOT, SCENARIO_DIR, config

from slam.core.estimator import Capability, Estimator
from slam.core.trace import TraceRecorder
from slam.core.types import EstimateResult, Step
from slam.demos import demo_episode
from slam.demos.demo_common import run
from slam.demos.demo_ekf_slam import EkfSlam

TRACES = REPO_ROOT / "document" / "public" / "data" / "traces"


@pytest.mark.parametrize("path", sorted(TRACES.glob("*/*.gz")), ids=lambda p: p.parent.name)
def test_published_traces_still_show_the_simulated_stream(path: Path, tmp_path: Path) -> None:
    out = tmp_path / "episode.jsonl"
    scenario = SCENARIO_DIR / path.name.replace(".py.jsonl.gz", ".yaml")
    demo_episode.main(["--scenario", str(scenario), "--trace", str(out)])

    def observed(lines: list[str]) -> list[dict[str, object]]:
        events = [json.loads(line) for line in lines]
        return [{k: v for k, v in e.items() if k != "seq"}
                for e in events if e["event"] == "step_observed"]

    published = gzip.decompress(path.read_bytes()).decode("utf-8").splitlines()
    assert observed(out.read_text(encoding="utf-8").splitlines()) == observed(published)


def _run_ekf(monkeypatch: pytest.MonkeyPatch, tmp_path: Path, scenario: str) -> Path:
    trace = tmp_path / "t.jsonl"
    monkeypatch.setattr(sys, "argv", [
        "demo", "--scenario", str(SCENARIO_DIR / f"{scenario}.yaml"),
        "--params", str(config("ekf_slam")), "--trace", str(trace),
    ])
    run("ekf_slam", EkfSlam)
    return trace


def test_an_estimator_ignores_loop_closures_it_does_not_declare(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    trace = _run_ekf(monkeypatch, tmp_path, "loop01_wrong_loops")
    last = json.loads(trace.read_text(encoding="utf-8").splitlines()[-1])
    assert last["event"] == "run_finished" and last["metrics"]["ate_rmse"] < 0.5


def test_an_estimator_that_needs_ids_rejects_detections(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    with pytest.raises(ValueError, match="ekf_slam needs landmarks"):
        _run_ekf(monkeypatch, tmp_path, "office01_unknown_ids")


class _Probe(Estimator):
    """Declares one param and records the value the demo injected."""

    needs: ClassVar[Capability] = Capability.CAMERA
    seen: ClassVar[dict[str, object]] = {}

    @property
    def name(self) -> str:
        return "probe"

    def required_capabilities(self) -> set[Capability]:
        return {self.needs}

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        self.poses = (*getattr(self, "poses", ()), step.gt)

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        type(self).seen = dict(self.params.values())
        return EstimateResult(poses=self.poses)


def _run_probe(monkeypatch: pytest.MonkeyPatch, tmp_path: Path, scenario: str, key: str) -> None:
    params = tmp_path / "probe.yaml"
    params.write_text(
        "algorithm: probe\nsection: foundations\nscenarios: []\nparams:\n"
        f"  - {{name: {key}, type: float, default: 1.0, description: probe}}\n", encoding="utf-8")
    monkeypatch.setattr(sys, "argv", [
        "demo", "--scenario", str(SCENARIO_DIR / f"{scenario}.yaml"),
        "--params", str(params), "--trace", str(tmp_path / "t.jsonl"),
    ])
    run("probe", _Probe)


def test_camera_params_are_injected(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    _run_probe(monkeypatch, tmp_path, "room03_camera_loop", "baseline")
    assert _Probe.seen == {"baseline": 0.12}
    _run_probe(monkeypatch, tmp_path, "room03_two_views", "fx")
    assert _Probe.seen == {"fx": 420.0}
    with pytest.raises(ValueError, match="baseline"):
        _run_probe(monkeypatch, tmp_path, "room03_two_views", "baseline")


def test_time_and_imu_params_are_injected(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    monkeypatch.setattr(_Probe, "needs", Capability.IMU)
    for key, value in (("tick", 0.1), ("sigma_accel", 0.02), ("gravity", 9.81)):
        _run_probe(monkeypatch, tmp_path, "room03_imu_walk", key)
        assert _Probe.seen == {key: value}
    _run_probe(monkeypatch, tmp_path, "hall01_lidar_loop", "lidar_sigma_range")
    assert _Probe.seen == {"lidar_sigma_range": 0.02}
    with pytest.raises(ValueError, match="sigma_gyro"):
        _run_probe(monkeypatch, tmp_path, "office01_landmarks", "sigma_gyro")
    with pytest.raises(ValueError, match="probe needs imu"):
        _run_probe(monkeypatch, tmp_path, "office01_landmarks", "seed_scale")
