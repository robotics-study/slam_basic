#include "slam/foundations/nonlinear_least_squares.hpp"

#include <cmath>
#include <stdexcept>

#include "slam/core/geometry.hpp"

namespace slam::foundations {

using core::Point;

namespace {

void require_pairs(const std::vector<Point>& landmarks, const std::vector<double>& bearings) {
  if (landmarks.size() != bearings.size()) {
    throw std::invalid_argument("one bearing per landmark is required");
  }
}

}  // namespace

core::Residual bearing_residual(const Point& landmark, double z, double sigma) {
  auto evaluate = [landmark, z](const std::vector<core::Vector>& values) {
    const double dx = landmark.x - values[0][0];
    const double dy = landmark.y - values[0][1];
    const double q = dx * dx + dy * dy;
    // At the landmark the bearing is undefined; a zero row leaves the step to the others.
    const core::Matrix jacobian =
        q == 0.0 ? core::Matrix{{0.0, 0.0}} : core::Matrix{{-(dy / q), dx / q}};
    return core::Evaluation{{core::wrap(z - std::atan2(dy, dx))}, {jacobian}};
  };
  return {{0}, {{1.0 / (sigma * sigma)}}, evaluate};
}

double bearing_cost(const Point& position, const std::vector<Point>& landmarks,
                    const std::vector<double>& bearings, double sigma) {
  require_pairs(landmarks, bearings);
  double total = 0.0;
  for (size_t i = 0; i < landmarks.size(); ++i) {
    const double e = core::wrap(
        bearings[i] - std::atan2(landmarks[i].y - position.y, landmarks[i].x - position.x));
    total += e * e / (sigma * sigma);
  }
  return total;
}

core::Result localize_from_bearings(const std::vector<Point>& landmarks,
                                    const std::vector<double>& bearings, double sigma,
                                    const Point& start, const core::Options& options) {
  require_pairs(landmarks, bearings);
  std::vector<core::Residual> residuals;
  for (size_t i = 0; i < landmarks.size(); ++i) {
    residuals.push_back(bearing_residual(landmarks[i], bearings[i], sigma));
  }
  return core::optimize({core::Variable{{start.x, start.y}, 2}}, residuals, options);
}

}  // namespace slam::foundations
