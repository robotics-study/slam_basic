"""The exporter must reproduce the committed web assets byte for byte."""

import sys
import tempfile
from collections.abc import Iterator
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
PUBLISHED = REPO / "document" / "public" / "data"
sys.path.insert(0, str(REPO / "tools" / "web_export"))

import export_web_assets as tool  # noqa: E402


@pytest.fixture
def data_dir(monkeypatch: pytest.MonkeyPatch) -> Iterator[Path]:
    # The tool prints paths relative to the repository, so the output has to lie inside it.
    scratch = REPO / "out"
    scratch.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=scratch) as tmp:
        monkeypatch.setattr(tool, "DATA_DIR", Path(tmp))
        yield Path(tmp)


def _run(monkeypatch: pytest.MonkeyPatch, *args: str) -> None:
    monkeypatch.setattr(sys, "argv", ["export_web_assets.py", *args])
    tool.main()


def test_export_reproduces_the_published_files(
    data_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    _run(monkeypatch, "--episodes", "room03_two_views,office01_unknown_ids", "--algos", "icp")
    written = [p.relative_to(data_dir) for p in data_dir.rglob("*") if p.is_file()]
    names = {str(p) for p in written}
    assert {"maps/room03.json", "scenarios/room03_camera_loop.json",
            "traces/episode/room03_two_views.py.jsonl.gz",
            "traces/episode/office01_unknown_ids.py.jsonl.gz",
            "traces/icp/room01_straight.py.jsonl.gz"} <= names
    for path in written:
        assert (data_dir / path).read_bytes() == (PUBLISHED / path).read_bytes(), path


def test_param_overrides_replace_the_defaults(tmp_path: Path) -> None:
    out = tool.params_file("mcl", {"n_min": "7", "epsilon": "0.25"}, tmp_path)
    defaults = {p["name"]: p["default"] for p in yaml.safe_load(out.read_text("utf-8"))["params"]}
    assert defaults["n_min"] == 7 and defaults["epsilon"] == 0.25
    with pytest.raises(SystemExit, match="exactly one"):
        tool.params_file("no_such_algorithm", {}, tmp_path)


def test_unknown_algorithms_and_oversized_traces_are_rejected(
    data_dir: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    with pytest.raises(SystemExit, match="exactly one"):
        _run(monkeypatch, "--algos", "no_such_algorithm")
    monkeypatch.setattr(tool, "MAX_EVENTS", 1)
    with pytest.raises(SystemExit, match="3 events > 1"):
        tool.export_trace("episode", REPO / "maps/scenarios/room03_two_views.yaml", None)


def test_read_pgm_formats(tmp_path: Path) -> None:
    ascii_file, binary, other = (tmp_path / n for n in ("a.pgm", "b.pgm", "c.pgm"))
    ascii_file.write_text("P2\n# comment\n2 1\n255\n0 255\n", encoding="ascii")
    binary.write_bytes(b"P5\n# comment\n2 1\n255\n\x00\xff")
    other.write_bytes(b"P6\n1 1\n255\n\x00\x00\x00")
    assert tool.read_pgm(ascii_file) == tool.read_pgm(binary) == (2, 1, [0, 255])
    with pytest.raises(ValueError, match="unsupported PGM"):
        tool.read_pgm(other)
