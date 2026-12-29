#pragma once

#include <array>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "slam/core/estimator.hpp"
#include "slam/core/types.hpp"

// ndt — Normal Distributions Transform (Biber & Strasser, IROS 2003) as pairwise scan matching,
// the C++ mirror of python/slam/registration/ndt.py, operation for operation. The reference scan
// is summarized by one normal distribution per cell of four overlapping grids, and the arriving
// scan is scored against them without pairing points. The model and the damped Newton solver
// are described in the Python module.

namespace slam::registration {

// One cell's distribution: (mu_x, mu_y, Sxx, Sxy, Syy, det S). The smaller eigenvalue of the
// scatter S is at least 0.001 of the larger one.
using CellDist = std::array<double, 6>;

// One of the four overlapping grids, keyed by (floor((x + shift_x)/cell), floor((y + shift_y)/cell)).
struct NdtGrid {
  double shift_x, shift_y;
  std::map<std::pair<int, int>, CellDist> cells;
};

// The grids shifted by half a cell in x, in y and in both. A cell with fewer than 3 points
// stores no distribution, and neither does one whose points all coincide.
std::vector<NdtGrid> build_ndt(const std::vector<slam::core::Point>& points, double cell_size);

// score(a): sum of the Gaussians over the source points and the grids. A point in a cell without
// a distribution contributes 0.
double ndt_score(const std::vector<slam::core::Point>& source, const std::vector<NdtGrid>& grids,
                 double cell_size, double ax, double ay, double ang);

// One NDT solve: the SE(2) element carrying `source` onto the field of `target`. Fixed
// order (see the module comment): scan-order accumulation, λ-doubling on the Sylvester
// minors, row-0 cofactor solve, strict-improvement halving line search. cos/sin pairs
// route through core/libm.hpp; exp binds directly (probe-verified bit-identical to
// CPython's math.exp across the score's exponent domain, like atan2/log — no pair fold
// exists for it) and floor is a hardware instruction.
slam::core::Twist ndt_step(const std::vector<slam::core::Point>& source,
                           const std::vector<slam::core::Point>& target, double cell_size,
                           double lam0, double eps, int max_iters);

// Normal Distributions Transform scan matching on the staircase scenario; the pose is
// the declared start pose composed with every recovered twist (Step.odom is never read
// — which defines this section). `final`: ndt_step is a free function, so no unit test needs
// to reach inside this class.
class Ndt final : public slam::core::Estimator {
 public:
  explicit Ndt(slam::core::ParamSet params);

  std::string name() const override { return "ndt"; }
  std::set<slam::core::Capability> required_capabilities() const override {
    return {slam::core::Capability::BEAM};
  }

  // t = 0 adopts the declared start pose (registration measures RELATIVE motion —
  // the absolute frame is a declaration, not a measurement). Every later step scores
  // the arriving scan against the previous one's field and composes the result; a
  // step without a scan carries the estimate forward untouched.
  void update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) override;
  slam::core::EstimateResult finalize(slam::core::TraceRecorder* recorder) override;

 private:
  double x0_, y0_, theta_deg_, cell_size_, lam0_, eps_;
  int max_iters_;
  bool has_pose_ = false;                // false until the first update adopts the start pose
  slam::core::Pose pose_{};              // running estimate (start pose composed with twists)
  std::vector<slam::core::Point> prev_;  // the previous step's scan (empty = none yet)
  std::vector<slam::core::Pose> poses_;  // readout history (index == step t)
};

}  // namespace slam::registration
