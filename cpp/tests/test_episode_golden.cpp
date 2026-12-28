// Every bit of every scenario's input stream is pinned. The constants are those of
// python/tests/test_episode_golden.py: equal digests mean bit-identical simulators.

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "episode_digest.hpp"
#include "slam/core/sim.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

namespace {

using Golden = std::vector<std::pair<std::string, std::uint64_t>>;

void expect_digests(const Golden& golden, bool with_loops) {
  for (const auto& [name, digest] : golden) {
    slam::maps::Scenario sc =
        slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/" + name + ".yaml"));
    slam::core::Episode ep = slam::core::build_episode(
        sc.grid, sc.waypoints, sc.step_meters, sc.sensor,
        sc.has_landmarks ? &sc.landmarks : nullptr, sc.sigma_xy, sc.sigma_theta, sc.seed,
        with_loops && sc.has_loops ? &sc.loops : nullptr, sc.has_camera ? &sc.camera : nullptr,
        sc.has_points ? &sc.points : nullptr, sc.has_poses3 ? &sc.poses3 : nullptr,
        sc.spline ? &*sc.spline : nullptr, sc.imu ? &*sc.imu : nullptr,
        sc.world ? &*sc.world : nullptr, sc.lidar ? &*sc.lidar : nullptr);
    EXPECT_EQ(slam::test::EpisodeDigest(ep).value(), digest) << name;
  }
}

}  // namespace

// Scenarios older than detections, loop closures and cameras. The digests were recorded
// from the simulator that lacked those features.
TEST(EpisodeGolden, FeaturesThatAreOffLeaveTheStreamUntouched) {
  expect_digests({{"blobs01_line", 0x56EEBC851D48A9F2},
                  {"corridor01_back_and_forth", 0xEF9E1B0B639E07C8},
                  {"corridor02_ambiguous", 0x6574E1FC54D6C554},
                  {"corridor03_drift", 0xE1482DDFEDFAD54C},
                  {"loop01_ring", 0xBD0812762B7AA36B},
                  {"office01_landmarks", 0x7BD699B10124D441},
                  {"office01_tour", 0xACDB52E8B2AAB9F1},
                  {"room01_straight", 0x3E721412B1A28CE6},
                  {"room02_diagonal", 0xF62A2E1807B34122}},
                 false);
}

TEST(EpisodeGolden, InputStreamIsBitIdentical) {
  expect_digests({{"loop01_ambiguous_places", 0x55F518382BA8930C},
                  {"loop01_scan_ring", 0x79CD1AD16C0A314C},
                  {"loop01_wrong_loops", 0x35A3AF29F5362D22},
                  {"office01_unknown_ids", 0xCA723BFF32AD3E1B},
                  {"room03_camera_imu", 0x5C44ABF35C6AB5C7},
                  {"corridor04_lidar_degenerate", 0xB59B50AA3AAAF75F},
                  {"hall01_lidar_loop", 0xCAF704F0F90D04DF},
                  {"room03_camera_loop", 0x7CF9CBDBBE5E68D0},
                  {"room03_imu_rest", 0x90FE9C231680B02F},
                  {"room03_imu_walk", 0xAA8CA638E075560E},
                  {"room03_two_views", 0xD950C74BCACEAB87},
                  {"room03_unmatched_views", 0x89B7BCCF0C8C71A3}},
                 true);
}
