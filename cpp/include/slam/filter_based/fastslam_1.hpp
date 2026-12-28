#pragma once

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "slam/core/estimator.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

// fastslam_1 — FastSLAM 1.0 (Montemerlo, Thrun, Koller & Wegbreit, AAAI 2002), with known
// and with unknown data association. A Rao-Blackwellized particle filter: the trajectory is
// represented by particles, and because the landmarks are conditionally independent given
// the trajectory, every particle carries one 2×2 EKF per landmark instead of one covariance
// over the map. The C++ mirror of python/slam/filter_based/fastslam_1.py, operation for
// operation.
//
// - STATE: M particles. Particle i holds a pose, a weight and its OWN map, a persistent
//   balanced binary tree whose leaves are the landmark Gaussians N(μ, Σ). With known ids the
//   id → slot table is shared, because all particles see the same ids. Slots are handed out
//   in order of first observation, as in ekf_slam.
// - PREDICT: the proposal is the motion model alone, x' = x ⊕ (u + ε). The observation does
//   not enter it. That is the difference to FastSLAM 2.0.
// - KNOWN id: EKF update of that one leaf at the particle's own pose, and the weight is
//   multiplied by the Gaussian likelihood N(z; ẑ, S), S = BΣBᵀ + R, evaluated BEFORE the
//   update.
// - NEW id: μ is the back-projected observation, Σ = B⁻¹RB⁻ᵀ. With a flat prior on the
//   landmark the likelihood of this observation is the same for every particle, so the
//   weight does not change.
// - NO id (`detections`): every particle associates on its own. For each detection it takes
//   the landmark of its map with the largest likelihood N(z; ẑ, S), or adds a new landmark
//   if none exceeds `new_landmark_likelihood`. That density is also the weight factor of a
//   new landmark: particles may disagree on whether a landmark is new, so the constant no
//   longer cancels. The candidates are the landmarks known before the step. Particles then
//   hold different numbers of landmarks, and a landmark's id is its slot in that particle's
//   map.
// - RESAMPLE: systematic, when N_eff = 1/Σw² < resample_threshold · M, and only in steps
//   that changed a weight. Copying a particle copies the pointer to its tree, not the tree.
// - READOUT: pose = weighted mean (heading through atan2 of the sin/cos sums) with the
//   standard deviations of the cloud. Landmarks = mean and standard deviation of the
//   mixture Σ_i w_i N(μ_i, Σ_i), the marginal of the estimated posterior. Without ids the
//   maps have no common landmarks to average, so the map of the particle with the largest
//   weight (ties: the smallest index) is reported and no landmark error is scored.
//
// DRAW ORDER (part of the contract). The stream is Rng(seed), separate from the simulator's.
//   t = 0  no draw: the start pose is known, all particles start there.
//   t ≥ 1  for i = 0..M−1: gaussian ε_x, gaussian ε_y, gaussian ε_θ (two uniforms each);
//          afterwards ONE uniform, only if this step resamples.
// Observations never draw. All sums run over ascending particle index, observations are
// processed in the order in which the simulator emits them.

namespace slam::filter_based {

// One leaf: mean (x, y) and the three distinct entries of the 2×2 covariance.
struct LandmarkGaussian {
  double x = 0.0;
  double y = 0.0;
  double s00 = 0.0;
  double s01 = 0.0;
  double s11 = 0.0;
};

// The map of one particle: slot → Gaussian, a persistent complete binary tree. Changing a
// leaf creates the `depth` inner nodes on the path to it and shares every other subtree
// with the old tree, which stays valid (Montemerlo et al. 2002, Fig. 3). Hence O(log N)
// per update and O(1) to copy a map when resampling.
class LandmarkTree {
 public:
  // Inner node or leaf. Never modified after construction, so particles can share it.
  struct Node {
    std::shared_ptr<const Node> left;
    std::shared_ptr<const Node> right;
    LandmarkGaussian leaf;  // used at depth `depth()` only
  };

  const LandmarkGaussian& get(int slot) const;
  LandmarkTree replaced(int slot, const LandmarkGaussian& leaf) const;
  LandmarkTree appended(const LandmarkGaussian& leaf) const;

  int size() const { return size_; }
  int depth() const { return depth_; }  // capacity is 2^depth
  const std::shared_ptr<const Node>& root() const { return root_; }

 private:
  std::shared_ptr<const Node> root_;
  int depth_ = 0;
  int size_ = 0;
};

// Not `final`: the unit tests reach the particle set through a probe subclass, mirroring
// how Python reads _particles/_w/_maps.
class FastSlam1 : public slam::core::Estimator {
 public:
  explicit FastSlam1(slam::core::ParamSet params);

  std::string name() const override { return "fastslam_1"; }
  std::set<slam::core::Capability> required_capabilities() const override {
    return {slam::core::Capability::LANDMARKS, slam::core::Capability::DETECTIONS};
  }

  void update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) override;
  slam::core::EstimateResult finalize(slam::core::TraceRecorder* recorder) override;

 protected:
  void move(const slam::core::Twist& u);
  LandmarkGaussian initial(const slam::core::Pose& pose, const slam::core::Detection& z) const;
  // Returns the updated Gaussian and log N(z; ẑ, S) up to the constant −log 2π, which is
  // common to all particles.
  std::pair<LandmarkGaussian, double> corrected(const slam::core::Pose& pose,
                                                const LandmarkGaussian& lm,
                                                const slam::core::Detection& z) const;
  // Update every particle's map and weight. True if a weight could have changed.
  bool observe(const std::vector<slam::core::LandmarkObs>& observations);
  // Like observe, but every particle decides which landmark each detection is.
  bool associate(const std::vector<slam::core::Detection>& detections);
  void reweight(const std::vector<double>& log_like);
  // The ancestor of every new particle, or nullopt if the set was kept.
  std::optional<std::vector<int>> resample();

  int m_;
  double threshold_, sigma_xy_, sigma_theta_, r_range_, r_bearing_;
  double log_new_;  // of 2π·new_landmark_likelihood: corrected() drops the factor 1/(2π)
  slam::core::Rng rng_;
  double inv_m_;

  std::vector<slam::core::Pose> particles_;
  std::vector<double> w_;
  std::vector<LandmarkTree> maps_;
  std::vector<int> ids_;  // slot -> landmark id, in order of first observation
  bool associating_ = false;  // true once detections without id arrive

 private:
  // The landmark id of one slot of a particle's map.
  int id_of(int slot) const { return associating_ ? slot : ids_[static_cast<size_t>(slot)]; }
  std::pair<slam::core::Pose, std::array<double, 3>> pose() const;
  std::vector<slam::core::LandmarkEstimate> landmarks() const;

  std::vector<slam::core::Pose> poses_;
};

}  // namespace slam::filter_based
