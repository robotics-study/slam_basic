#pragma once

// Measurement models of a range scan in a known map. C++ mirror of
// python/slam/foundations/range_models.py, same operation order.
//
// - Beam model: a four-part mixture around the range that a ray cast predicts, with EM for
//   its parameters (Thrun, Burgard & Fox, Probabilistic Robotics, ch. 6; Fox, Burgard &
//   Thrun 1999).
// - Likelihood field: the distance of the end point to the nearest obstacle, read from a
//   table. The table is the exact Euclidean distance transform of Felzenszwalb &
//   Huttenlocher (2012).
// - Scan correlation: the correlation coefficient between the cells that the scan observes
//   and the same cells of the map.
//
// A beam without an echo has the range r_max.

#include <array>
#include <vector>

#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

namespace slam::foundations {

struct Beam {
  double bearing = 0.0;
  double range = 0.0;
};
using Scan = std::vector<Beam>;

// --- beam model ---

// Mixture weights (sum 1), sigma of a correct reading (m), rate of unexpected obstacles
// (1/m) and the maximum range (m).
struct BeamModel {
  double hit = 0.0;
  double short_ = 0.0;
  double maximum = 0.0;
  double random = 0.0;
  double sigma = 0.0;
  double rate = 0.0;
  double r_max = 0.0;
};

// The four weighted parts of p(r | expected), in the order of the weights. r_max carries a
// point mass. The value there is a probability, below r_max a density in 1/m, and the
// integral over [0, r_max) plus the point mass is 1.
std::array<double, 4> beam_components(double r, double expected, const BeamModel& m);
double beam_density(double r, double expected, const BeamModel& m);
// One reading: first the component, then a value from it.
double sample_range(double expected, const BeamModel& m, core::Rng& rng);

struct Reading {
  double range = 0.0;
  double expected = 0.0;
};
// One EM iterate and the log-likelihood of the readings under it.
struct Fit {
  BeamModel model;
  double log_likelihood = 0.0;
};
// EM on measured and expected ranges. The result holds the start and every iterate. The step
// for sigma treats the normalizer of the Gaussian as constant, which holds as long as the
// expected ranges stay a few sigma away from 0 and r_max. Throws if a reading has zero
// density.
std::vector<Fit> fit_beam_model(const std::vector<Reading>& readings, const BeamModel& start,
                                int iterations);

double expected_range(const core::ScanGrid& grid, const core::Pose& pose, double bearing,
                      double r_max);
double beam_log_likelihood(const core::ScanGrid& grid, const core::Pose& pose, const Scan& scan,
                           const BeamModel& m);

// --- likelihood field ---

// Weights of a correct and of a random reading, sigma of the distance (m), maximum range.
struct FieldModel {
  double hit = 0.0;
  double random = 0.0;
  double sigma = 0.0;
  double r_max = 0.0;
};
using DistanceField = std::vector<std::vector<double>>;

// Distance (m) of every cell center to the center of the nearest occupied cell.
DistanceField distance_field(const core::ScanGrid& grid);
// Distance (m) of a point to the nearest obstacle surface. Bilinear between the four cell
// centers around the point, so that it is continuous. Half a cell separates the center of an
// occupied cell and its surface. Points outside the map take the value at its border.
double distance_at(const core::ScanGrid& grid, const DistanceField& field, double x, double y);
// Log of the product over beams. A beam without an echo has no end point and is skipped.
double field_log_likelihood(const core::ScanGrid& grid, const DistanceField& field,
                            const core::Pose& pose, const Scan& scan, const FieldModel& m);

// --- scan correlation ---

// Correlation coefficient in [-1, 1] between the scan, drawn into the grid at `pose`, and the
// map, over the cells that the scan observes. 0 if either side is constant.
double scan_correlation(const core::ScanGrid& grid, const core::Pose& pose, const Scan& scan,
                        double r_max);

}  // namespace slam::foundations
