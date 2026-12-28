#pragma once

// Fixed-lag smoothing: the poses of the last steps and the landmarks, older poses
// marginalized. C++ mirror of python/slam/graph_based/sliding_window.py.
//
// When the window exceeds its size, the oldest pose leaves. `marginalize` replaces all
// residuals of that pose by one linear residual on its neighbors, the prior (Sibley, Matthies
// & Sukhatme, JFR 2010). The prior cannot be linearized again. If the variables it contains
// are linearized at newer estimates in the remaining residuals, the sum fixes the heading of
// the whole map although no measurement does. Keeping the first linearization point of every
// variable in the prior avoids this (Huang, Mourikis & Roumeliotis, ISER 2008).

#include <map>
#include <optional>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::graph_based {

// What happens to the oldest pose when it leaves the window.
enum class Strategy {
  Fixed,          // its measurements are dropped, the next pose is held at its estimate
  Marginalized,   // prior, all other residuals linearized at the current estimate
  FirstEstimates  // prior, variables in the prior keep their first linearization point
};

struct WindowSettings {
  int window = 2;  // number of poses that are kept, at least 2
  Strategy strategy = Strategy::Marginalized;
  core::Pose start;
  core::Matrix prior;   // information of the start pose
  core::Matrix motion;  // information of one odometry measurement
  core::Matrix sensor;  // information of one (range, bearing) observation
  int max_iterations = 20;
  double step_tolerance = 1e-6;
};

// The estimate after one step.
struct Frame {
  std::vector<core::Pose> poses;  // the window, oldest first
  std::map<int, core::Point> landmarks;
  core::Matrix covariance;  // of the newest pose
  int iterations = 0;
};

// |e + A (x - x0)|^2 on the variables `keys`, stacked in this order.
struct Prior {
  std::vector<int> keys;
  core::Matrix a;
  core::Vector e;
  std::vector<core::Vector> at;
};

// The increment that takes `origin` to `value`; the third entry of a pose is an angle.
core::Vector difference(const core::Vector& value, const core::Vector& origin);

core::Residual prior_as_residual(const Prior& prior);

// One linear residual that stands for `residuals`, all of which contain variable `gone`.
Prior marginalize(const std::vector<core::Residual>& residuals,
                  const std::vector<core::Vector>& state, int gone);

// The same error with the Jacobians evaluated at `points` where one is given.
core::Residual held(const core::Residual& residual,
                    std::vector<std::optional<core::Vector>> points);

class SlidingWindow {
 public:
  // Throws std::invalid_argument when the window has fewer than 2 poses.
  explicit SlidingWindow(WindowSettings settings);

  Frame update(const core::Step& step);

  // The residuals with the linearization points that the strategy prescribes.
  std::vector<core::Residual> linearized() const;

 private:
  void drop_oldest();
  Frame solve();

  // A landmark id and its variable number, in order of first observation.
  struct Slot {
    int id = 0;
    int variable = 0;
  };

  WindowSettings settings_;
  std::vector<core::Vector> values_;  // numbered in the order of appearance
  std::vector<int> window_;           // variable numbers of the poses
  std::vector<Slot> slots_;
  std::vector<core::Residual> residuals_;
  std::map<int, core::Vector> points_;  // frozen linearization points
  std::optional<int> anchor_;           // pose that is held fixed
};

}  // namespace slam::graph_based
