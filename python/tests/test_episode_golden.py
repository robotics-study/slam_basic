"""Every bit of every scenario's input stream is pinned (C++ asserts the same constants).

BEFORE lists the scenarios older than detections, loop closures and cameras. Their digests
were recorded from the simulator that lacked those features, so they prove that a feature
which is off leaves the stream untouched."""

from dataclasses import replace

import pytest
from conftest import SCENARIO_DIR
from episode_digest import episode_digest

from slam.demos.demo_common import episode_of
from slam.maps.loader import load_scenario

BEFORE = {
    "blobs01_line": 0x56EEBC851D48A9F2,
    "corridor01_back_and_forth": 0xEF9E1B0B639E07C8,
    "corridor02_ambiguous": 0xF7BE70AB155BD3B6,
    "corridor03_drift": 0xE1482DDFEDFAD54C,
    "loop01_ring": 0xBD0812762B7AA36B,
    "office01_landmarks": 0x7BD699B10124D441,
    "office01_tour": 0xACDB52E8B2AAB9F1,
    "room01_straight": 0x3E721412B1A28CE6,
    "room02_diagonal": 0xF62A2E1807B34122,
}

GOLDEN = {
    "corridor04_lidar_degenerate": 0xB59B50AA3AAAF75F,
    "hall01_lidar_loop": 0xCAF704F0F90D04DF,
    "loop01_ambiguous_places": 0x55F518382BA8930C,
    "loop01_scan_ring": 0x79CD1AD16C0A314C,
    "loop01_wrong_loops": 0x35A3AF29F5362D22,
    "office01_unknown_ids": 0xCA723BFF32AD3E1B,
    "room03_camera_imu": 0x5C44ABF35C6AB5C7,
    "room03_camera_loop": 0x7CF9CBDBBE5E68D0,
    "room03_imu_rest": 0x90FE9C231680B02F,
    "room03_imu_walk": 0xAA8CA638E075560E,
    "room03_two_views": 0xD950C74BCACEAB87,
    "room03_unmatched_views": 0x89B7BCCF0C8C71A3,
}


@pytest.mark.parametrize("name", BEFORE)
def test_features_that_are_off_leave_the_stream_untouched(name: str) -> None:
    scenario = replace(load_scenario(SCENARIO_DIR / f"{name}.yaml"), loops=None)
    assert episode_digest(episode_of(scenario)) == BEFORE[name]


@pytest.mark.parametrize("name", GOLDEN)
def test_input_stream_is_bit_identical(name: str) -> None:
    episode = episode_of(load_scenario(SCENARIO_DIR / f"{name}.yaml"))
    assert episode_digest(episode) == GOLDEN[name]
