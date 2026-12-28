#pragma once

#include <optional>
#include <vector>

#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// Simulated loop closure front end (spec/data_formats.md, "loop closure 제약").
//
// A pose graph back end consumes the constraints a front end found. This class produces
// that output directly from ground truth: correct constraints at revisited poses, wrong
// ones between places that look the same, and wrong ones between unrelated places. Each
// kind draws from its own substream, so raising the share of wrong constraints leaves the
// correct ones, the observations and the odometry bit-identical.
//
// `config` and `poses` must outlive the simulator. observe(step) must be called for
// step.t = 0, 1, 2, ... in order, because every call advances the substreams.
class LoopClosureSimulator {
 public:
  LoopClosureSimulator(const LoopClosureConfig& config, const std::vector<Pose>& poses,
                       long long seed);

  // Fill step.loops / step.loop_inliers, sorted by the past step i.
  void observe(Step& step);

 private:
  struct Labeled {
    LoopClosure loop;
    bool correct;
  };

  std::optional<int> nearest(const Pose& target, const std::vector<int>& candidates) const;
  LoopClosure measure(Rng& rng, int i, const Pose& target) const;
  void add_correct(int j, int n_past, std::vector<Labeled>& found);
  void add_aliased(int j, int n_past, std::vector<Labeled>& found);
  void add_mistake(const PlaceAlias& alias, const Pose& origin, const Pose& twin, int j, int n_past,
                   std::vector<Labeled>& found);
  void add_random(int j, int n_past, std::vector<Labeled>& found);

  const LoopClosureConfig& config_;
  const std::vector<Pose>& poses_;
  Rng rng_true_;
  Rng rng_alias_;
  Rng rng_random_;
};

}  // namespace slam::core
