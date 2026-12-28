#pragma once

// Data association on a landmark map: which landmark does each detection show? C++ mirror of
// python/slam/features/data_association.py, the same operations in the same order.
//
// - compatible: the gate. A pair is individually compatible if the squared Mahalanobis
//   distance of its innovation is below the chi-square quantile with 2 degrees of freedom.
// - nearest_neighbor: every detection takes the compatible landmark of smallest distance.
//   The decisions are independent, so two detections may take the same landmark.
// - joint_compatibility: the branch and bound search of Neira & Tardos (T-RA 2001, JCBB) for
//   the largest set of pairs whose innovations are compatible TOGETHER. Ties in size go to
//   the smaller joint distance.
//
// localize runs the extended Kalman filter over a whole drive with either of them.

#include <optional>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/pose_gaussian.hpp"
#include "slam/core/types.hpp"

namespace slam::features {

inline constexpr int kUnpaired = -1;

enum class Method { NEAREST, JOINT, GIVEN };

// Innovations of several pairs taken together, with their covariance S = H P H^T + R in
// factored form: S = L L^T and w = L^-1 y, so the joint distance y^T S^-1 y is |w|^2.
// Adding a pair appends two rows and leaves the others as they are.
struct Stack {
  core::Matrix h;
  core::Matrix low;
  core::Vector w;
  double distance = 0.0;
};

// The stack with one more pair. The distance never decreases.
Stack stacked(Stack stack, const core::Innovation& one, const core::Matrix& covariance,
              const core::Vector& r);

// An individually compatible pair of a detection.
struct Candidate {
  int landmark = 0;
  core::Innovation innovation;
  double distance = 0.0;
};

// The landmarks inside the gate of one detection, nearest first.
std::vector<Candidate> compatible(const core::PoseEstimate& predicted,
                                  const std::vector<core::Point>& landmarks,
                                  const core::Detection& z, const core::Vector& r,
                                  double confidence);

using Options = std::vector<std::vector<Candidate>>;

// The nearest compatible landmark of every detection, or kUnpaired.
std::vector<int> nearest_neighbor(const Options& options);

struct Search {
  std::vector<int> pairs;  // per detection the index of its landmark, or kUnpaired
  double distance = 0.0;   // joint distance of the pairs
  int nodes = 0;           // number of hypotheses the search has looked at
};

// Largest jointly compatible set of pairs, each landmark used at most once.
Search joint_compatibility(const Options& options, const core::Matrix& covariance,
                           const core::Vector& r, double confidence);

// One step of a drive: the odometry that arrived (none at the start), the detections and
// their true landmarks (kUnpaired = false detection), which only Method::GIVEN reads.
struct Frame {
  std::optional<core::Twist> odom;
  std::vector<core::Detection> detections;
  std::vector<int> ids;
};

// Result of one step: the prediction, the pairs chosen from it and the correction.
struct Tracked {
  core::PoseEstimate predicted;
  core::PoseEstimate estimate;
  std::vector<int> pairs;
};

// EKF localization with the association chosen by `method` in every step.
std::vector<Tracked> localize(const std::vector<Frame>& frames,
                              const std::vector<core::Point>& landmarks,
                              const core::PoseEstimate& start, const core::Matrix& q,
                              const core::Vector& r, Method method, double confidence);

}  // namespace slam::features
