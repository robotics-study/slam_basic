#pragma once

// RANSAC: fitting a model to data that contain outliers. C++ mirror of
// python/slam/core/ransac.py, same draws in the same order.
//
// Draws minimal samples, fits a model to each and keeps the one that the most data agree
// with (Fischler & Bolles, CACM 24(6), 1981). The number of samples follows from the
// largest consensus set found so far (Hartley & Zisserman, Multiple View Geometry, 2nd
// ed., Sec. 4.7). Nothing here knows what a model is.

#include <algorithm>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "slam/core/rng.hpp"

namespace slam::core {

struct Trial {
  std::vector<int> sample;
  int support = -1;  // size of the consensus set of the best model from this sample, -1: none
  int best = 0;      // largest support so far
  int needed = 0;    // samples required for the confidence, given `best`
};

template <class Model>
struct RansacResult {
  Model model;
  std::vector<int> inliers;
  std::vector<Trial> trials;
};

// Smallest N with 1 - (1 - w^s)^N >= confidence, at most `limit`.
int required_samples(double inlier_ratio, int sample_size, double confidence, int limit);

// `fit(sample)` returns the models through a sample as a vector: none when it is
// degenerate, several when the minimal problem has several solutions. `error(model, i)` is
// a nonnegative distance, and a datum is an inlier when it is at most `threshold`. The
// first model with the largest support wins. nullopt when no sample gave a model with
// sample_size inliers.
template <class Model, class Fit, class Error>
std::optional<RansacResult<Model>> ransac(int count, int sample_size, Fit fit, Error error,
                                          double threshold, Rng& rng, double confidence = 0.99,
                                          int max_trials = 1000) {
  if (!(0.0 < confidence && confidence < 1.0) || max_trials < 1) {
    throw std::invalid_argument("ransac: 0 < confidence < 1 and max_trials >= 1 required");
  }
  if (count < sample_size) return std::nullopt;
  // Partial Fisher-Yates: exactly sample_size draws per trial, without repetition. The
  // order left by one trial is as good a start for the next as any other.
  std::vector<int> order(static_cast<size_t>(count));
  std::iota(order.begin(), order.end(), 0);
  std::optional<RansacResult<Model>> found;
  std::vector<Trial> trials;
  int best = sample_size - 1, needed = max_trials;
  while (static_cast<int>(trials.size()) < needed) {
    for (int k = 0; k < sample_size; ++k) {
      const int j = k + rng.below(count - k);
      std::swap(order[static_cast<size_t>(k)], order[static_cast<size_t>(j)]);
    }
    const std::vector<int> sample(order.begin(), order.begin() + sample_size);
    int support = -1;
    for (const Model& model : fit(sample)) {
      std::vector<int> inliers;
      for (int i = 0; i < count; ++i) {
        if (error(model, i) <= threshold) inliers.push_back(i);
      }
      const int size = static_cast<int>(inliers.size());
      support = std::max(support, size);
      if (size > best) {
        best = size;
        found = RansacResult<Model>{model, std::move(inliers), {}};
        needed = required_samples(static_cast<double>(best) / count, sample_size, confidence,
                                  max_trials);
      }
    }
    trials.push_back({sample, support, found ? best : 0, needed});
  }
  if (found) found->trials = std::move(trials);
  return found;
}

}  // namespace slam::core
