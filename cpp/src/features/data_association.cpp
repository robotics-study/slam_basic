#include "slam/features/data_association.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "slam/core/stats.hpp"

namespace slam::features {

using namespace slam::core;

namespace {

class BranchAndBound {
 public:
  BranchAndBound(const Options& options, const Matrix& covariance, const Vector& r,
                 double confidence)
      : options_(options), covariance_(covariance), r_(r), n_(static_cast<int>(options.size())) {
    gates_.push_back(0.0);
    for (int k = 1; k <= n_; ++k) gates_.push_back(chi2_quantile(confidence, 2 * k));
    best_.pairs.assign(options.size(), kUnpaired);
  }

  Search run() {
    search(0, 0, {});
    return best_;
  }

 private:
  // Can a completion with at most `reachable` pairs still replace the best one? The distance
  // only grows along a branch, so an equal size needs a smaller distance now.
  bool promising(int reachable, double distance) const {
    return reachable > best_size_ || (reachable == best_size_ && distance < best_.distance);
  }

  void search(int i, int size, const Stack& stack) {
    ++best_.nodes;
    if (i == n_) {
      if (promising(size, stack.distance)) {
        best_.pairs = pairs_;
        best_.distance = stack.distance;
        best_size_ = size;
      }
      return;
    }
    for (const Candidate& option : options_[static_cast<size_t>(i)]) {
      if (std::find(pairs_.begin(), pairs_.end(), option.landmark) != pairs_.end()) continue;
      const Stack grown = stacked(stack, option.innovation, covariance_, r_);
      if (grown.distance <= gates_[static_cast<size_t>(size + 1)] &&
          promising(size + n_ - i, grown.distance)) {
        pairs_.push_back(option.landmark);
        search(i + 1, size + 1, grown);
        pairs_.pop_back();
      }
    }
    if (promising(size + n_ - i - 1, stack.distance)) {
      pairs_.push_back(kUnpaired);
      search(i + 1, size, stack);
      pairs_.pop_back();
    }
  }

  const Options& options_;
  const Matrix& covariance_;
  const Vector& r_;
  int n_;
  std::vector<double> gates_;
  std::vector<int> pairs_;  // of the branch being searched
  Search best_;
  int best_size_ = 0;
};

}  // namespace

Stack stacked(Stack stack, const Innovation& one, const Matrix& covariance, const Vector& r) {
  for (size_t i = 0; i < 2; ++i) {
    const Vector& row = one.h[i];
    Vector ph(3, 0.0);
    for (size_t a = 0; a < 3; ++a) {
      for (size_t b = 0; b < 3; ++b) ph[a] += covariance[a][b] * row[b];
    }
    auto times = [&ph](const Vector& v) { return v[0] * ph[0] + v[1] * ph[1] + v[2] * ph[2]; };
    Vector cross;
    for (const Vector& other : stack.h) cross.push_back(times(other));
    Vector left = solve_lower(stack.low, cross);
    double pivot = times(row) + r[i];
    double rest = one.y[i];
    for (size_t a = 0; a < left.size(); ++a) {
      pivot -= left[a] * left[a];
      rest -= left[a] * stack.w[a];
    }
    const double root = std::sqrt(pivot);  // pivot >= r[i] > 0: conditional variance of this row
    left.push_back(root);
    stack.h.push_back(row);
    stack.low.push_back(std::move(left));
    stack.w.push_back(rest / root);
    stack.distance += stack.w.back() * stack.w.back();
  }
  return stack;
}

std::vector<Candidate> compatible(const PoseEstimate& predicted,
                                  const std::vector<Point>& landmarks, const Detection& z,
                                  const Vector& r, double confidence) {
  const double gate = chi2_quantile(confidence, 2);
  std::vector<Candidate> found;
  for (size_t k = 0; k < landmarks.size(); ++k) {
    Innovation one = innovation(predicted.pose, landmarks[k], z.range, z.bearing);
    const double distance = stacked({}, one, predicted.covariance, r).distance;
    if (distance <= gate) found.push_back({static_cast<int>(k), std::move(one), distance});
  }
  std::sort(found.begin(), found.end(), [](const Candidate& a, const Candidate& b) {
    return std::pair(a.distance, a.landmark) < std::pair(b.distance, b.landmark);
  });
  return found;
}

std::vector<int> nearest_neighbor(const Options& options) {
  std::vector<int> pairs;
  for (const auto& found : options) {
    pairs.push_back(found.empty() ? kUnpaired : found.front().landmark);
  }
  return pairs;
}

Search joint_compatibility(const Options& options, const Matrix& covariance, const Vector& r,
                           double confidence) {
  return BranchAndBound(options, covariance, r, confidence).run();
}

std::vector<Tracked> localize(const std::vector<Frame>& frames,
                              const std::vector<Point>& landmarks, const PoseEstimate& start,
                              const Matrix& q, const Vector& r, Method method,
                              double confidence) {
  PoseEstimate estimate = start;
  std::vector<Tracked> track;
  for (const Frame& frame : frames) {
    if (frame.odom) estimate = propagate(estimate, *frame.odom, q);
    const PoseEstimate predicted = estimate;
    std::vector<int> pairs = frame.ids;
    if (method != Method::GIVEN) {
      Options options;
      for (const Detection& z : frame.detections) {
        options.push_back(compatible(predicted, landmarks, z, r, confidence));
      }
      pairs = method == Method::NEAREST
                  ? nearest_neighbor(options)
                  : joint_compatibility(options, predicted.covariance, r, confidence).pairs;
    }
    std::vector<Innovation> seen;
    for (size_t i = 0; i < pairs.size(); ++i) {
      if (pairs[i] == kUnpaired) continue;
      const Detection& z = frame.detections[i];
      seen.push_back(innovation(predicted.pose, landmarks[static_cast<size_t>(pairs[i])], z.range,
                                z.bearing));
    }
    estimate = correct(predicted, seen, r);
    track.push_back({predicted, estimate, std::move(pairs)});
  }
  return track;
}

}  // namespace slam::features
