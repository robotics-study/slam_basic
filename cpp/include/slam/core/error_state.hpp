#pragma once

#include <functional>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/strapdown.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// Error-state Kalman filter on rotation, position, velocity, IMU biases and gravity. C++ mirror
// of python/slam/core/error_state.py, same operation order.
//
// The estimate x is a point on a manifold, and the filter keeps the covariance of an
// 18-dimensional error delta = (dtheta, dp, dv, dbg, dba, dg) with x_true = x [+] delta, where
// [+] multiplies the rotation by Exp(dtheta) from the right and adds the other parts.
// `propagate` integrates IMU samples. `iterated_update` is Gauss-Newton on the negative log
// posterior, whose first iteration is the update of the extended Kalman filter (Bell & Cathey,
// IEEE TAC 38(2), 1993; Xu & Zhang, RA-L 6(2), 2021, for this state).
//
// A sensor enters only through a function that adds H^T R^-1 H and H^T R^-1 r, so the size of
// the solved system does not grow with the number of measurements.

inline constexpr int kErrorDim = 18;

struct InertialState {
  NavState nav;
  ImuBias bias;
  Vec3 gravity{};
};

// Estimate and covariance of its error.
struct Belief {
  InertialState state;
  Matrix cov;
};

// Sums over all measurements at one linearization point: lam = H^T R^-1 H and b = H^T R^-1 r
// with r = z - h(x) and H the derivative of h(x [+] delta) at zero.
struct Information {
  Matrix lam = zeros(kErrorDim, kErrorDim);
  Vector b = Vector(kErrorDim, 0.0);
};

using Measure = std::function<Information(const InertialState&)>;

struct Update {
  Belief belief;
  std::vector<InertialState> iterates;  // from the prior mean to the result
  bool converged = false;
};

InertialState plus(const InertialState& x, const Vector& d);  // x [+] d
// The d with x [+] d = y.
Vector minus(const InertialState& y, const InertialState& x);

// The belief at the stamp of sample b, given the belief at the stamp of sample a.
Belief propagate(const Belief& belief, const ImuSample& a, const ImuSample& b,
                 const ImuNoise& noise);

// Lower L with L L^T = p for a positive SEMIdefinite p. A direction without variance (a
// quantity assumed known) gives a zero column.
Matrix square_root(const Matrix& p);
// The covariance after the estimate absorbed the correction dtheta: G P G^T with
// G = blockdiag(Jr(dtheta), I).
Matrix reset(const Matrix& cov, const Vec3& dtheta);

// At most `iterations` Gauss-Newton steps, stopped when no component of the increment exceeds
// `tolerance`. One iteration is the update of the error-state EKF. Throws std::invalid_argument
// when the measurement is not finite.
Update iterated_update(const Belief& belief, const Measure& measure, int iterations,
                       double tolerance);

}  // namespace slam::core
