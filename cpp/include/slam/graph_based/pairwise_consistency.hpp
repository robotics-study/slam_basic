#pragma once

#include <map>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

// Pairwise consistent measurement set maximization (Mangelson et al., ICRA 2018). The C++
// mirror of python/slam/graph_based/pairwise_consistency.py.
//
// Two loop closures are consistent if the loop they form with the odometry between their
// end points returns to its start within the covariance of that loop. The largest set in
// which every pair is consistent is a maximum clique of the consistency graph. It is
// selected before the optimization and does not depend on an initial guess.

namespace slam::graph_based {

// A loop closure: the measured pose `d` of node j in the frame of node i.
struct Loop {
  int i = 0;
  int j = 0;
  slam::core::Twist d;
};

// A relative pose with the covariance of its three components.
struct Relative {
  slam::core::Pose mean;
  slam::core::Matrix covariance;
};

// a (+) b of two independent relative poses, covariance to first order (Smith, Self &
// Cheeseman, 1990).
Relative compound(const Relative& a, const Relative& b);
// (-) a: the frame of the origin seen from a.
Relative inverse(const Relative& a);

// Composed odometry between any two nodes, propagated once per start node.
class Odometry {
 public:
  Odometry(const std::vector<slam::core::Twist>& steps, const slam::core::Matrix& covariance);
  Relative between(int i, int j);

 private:
  std::vector<Relative> steps_;
  std::map<int, std::vector<Relative>> from_;
};

// Squared Mahalanobis norm of (-)z_a (+) x(a.i, b.i) (+) z_b (+) x(b.j, a.j), which is zero
// for error-free measurements and chi-square distributed with 3 degrees of freedom for
// correct ones.
double loop_error(const Loop& a, const Loop& b, Odometry& odometry,
                  const slam::core::Matrix& covariance);

// Largest set of mutually adjacent vertices, ascending. Branch and bound: a greedy coloring
// of the candidates bounds the clique they can add, because vertices of one color are
// pairwise not adjacent (Tomita & Seki, 2003).
std::vector<int> maximum_clique(const std::vector<std::vector<bool>>& adjacent);

// Indices of the largest pairwise consistent subset of the loop closures.
std::vector<int> consistent_set(const std::vector<Loop>& loops, Odometry& odometry,
                                const slam::core::Matrix& covariance, double threshold);

}  // namespace slam::graph_based
