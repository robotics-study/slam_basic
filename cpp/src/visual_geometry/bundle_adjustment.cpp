#include "slam/visual_geometry/bundle_adjustment.hpp"

#include <map>

#include "slam/core/factors.hpp"
#include "slam/core/linalg.hpp"
#include "slam/core/reprojection.hpp"
#include "slam/core/robust_loss.hpp"
#include "slam/core/se3.hpp"

namespace slam::visual_geometry {

using core::CameraConfig;
using core::Matrix;
using core::Pose3;
using core::Rotation;
using core::Vec3;
using core::Vector;

namespace {

struct Problem {
  std::vector<core::Variable> variables;
  std::vector<core::Residual> residuals;
};

Problem problem_of(const CameraConfig& camera, const Bundle& start,
                   const std::vector<Observation>& observations, const std::set<int>& fixed_poses,
                   double sigma) {
  const int count = static_cast<int>(start.poses.size());
  std::set<int> seen;
  for (const Observation& o : observations) seen.insert(o.point);
  Problem out;
  for (int i = 0; i < count; ++i) {
    out.variables.push_back(
        core::pose3_variable(start.poses[static_cast<size_t>(i)], fixed_poses.count(i) > 0));
  }
  // A point in no image has a zero block, which makes the whole system singular.
  for (size_t j = 0; j < start.points.size(); ++j) {
    out.variables.push_back(
        core::point3_variable(start.points[j], seen.count(static_cast<int>(j)) == 0));
  }
  for (const Observation& o : observations) {
    out.residuals.push_back(
        core::reprojection_residual(o.pose, count + o.point, camera, o.pixel, sigma));
  }
  return out;
}

}  // namespace

core::WeightFn huber_weights(double width) {
  return [width](int, const Vector& chi2) {
    Vector out;
    for (const double c : chi2) out.push_back(core::huber(c, width * width));
    return out;
  };
}

Bundle bundle_at(size_t count, const std::vector<Vector>& state) {
  Bundle out;
  for (size_t k = 0; k < state.size(); ++k) {
    if (k < count) {
      out.poses.push_back(core::to_pose3(state[k]));
    } else {
      out.points.push_back(core::to_vec3(state[k]));
    }
  }
  return out;
}

std::vector<int> points_first(int count, const std::vector<int>& free) {
  std::vector<int> out;
  for (const int v : free) {
    if (v >= count) out.push_back(v);
  }
  for (const int v : free) {
    if (v < count) out.push_back(v);
  }
  return out;
}

BundleResult bundle_adjust(const CameraConfig& camera, const Bundle& start,
                           const std::vector<Observation>& observations,
                           const BundleOptions& options) {
  const Problem problem =
      problem_of(camera, start, observations, options.fixed_poses, options.sigma);
  std::vector<int> free;
  for (size_t k = 0; k < problem.variables.size(); ++k) {
    if (!problem.variables[k].fixed) free.push_back(static_cast<int>(k));
  }
  core::Options solver;
  solver.max_iterations = options.max_iterations;
  solver.step_tolerance = options.step_tolerance;
  solver.order = points_first(static_cast<int>(start.poses.size()), free);
  core::Result result =
      core::optimize(problem.variables, problem.residuals, solver,
                     options.huber ? huber_weights(*options.huber) : core::WeightFn{});
  Bundle bundle = bundle_at(start.poses.size(), result.state);
  return {std::move(bundle), std::move(result)};
}

core::System normal_equations(const CameraConfig& camera, const Bundle& at,
                              const std::vector<Observation>& observations,
                              const std::set<int>& fixed_poses, double sigma) {
  const Problem problem = problem_of(camera, at, observations, fixed_poses, sigma);
  std::vector<Vector> state;
  for (const core::Variable& v : problem.variables) state.push_back(v.value);
  return core::build_system(problem.variables, problem.residuals, state);
}

ReducedSystem reduced_system(const core::System& system, int count) {
  ReducedSystem out;
  std::map<int, size_t> row;
  for (const int v : system.free) {
    if (v >= count) continue;
    row[v] = 6 * out.poses.size();
    out.poses.push_back(v);
  }
  const int size = 6 * static_cast<int>(out.poses.size());
  out.s = core::zeros(size, size);
  out.rhs.assign(static_cast<size_t>(size), 0.0);
  for (const int v : out.poses) {
    const Matrix block = system.h(v, v);
    for (size_t r = 0; r < 6; ++r) {
      out.rhs[row[v] + r] = system.b[static_cast<size_t>(v)][r];
      for (size_t c = 0; c < 6; ++c) out.s[row[v] + r][row[v] + c] = block[r][c];
    }
  }
  std::map<int, std::vector<int>> seen;
  for (const auto& [i, j] : system.pairs()) seen[j].push_back(i);
  for (const auto& [j, cameras] : seen) {
    const Matrix inverse = core::spd_inverse(system.h(j, j));
    for (const int a : cameras) {
      const Matrix gain = core::matmul(system.h(a, j), inverse);
      for (size_t r = 0; r < 6; ++r) {
        for (size_t k = 0; k < 3; ++k) {
          out.rhs[row[a] + r] -= gain[r][k] * system.b[static_cast<size_t>(j)][k];
        }
      }
      for (const int b : cameras) {
        const Matrix block = core::matmul(gain, core::transposed(system.h(b, j)));
        for (size_t r = 0; r < 6; ++r) {
          for (size_t c = 0; c < 6; ++c) out.s[row[a] + r][row[b] + c] -= block[r][c];
        }
      }
    }
  }
  return out;
}

std::vector<std::vector<Vector>> gauge_directions(const Bundle& bundle) {
  std::vector<std::vector<Vector>> out;
  for (size_t d = 0; d < 7; ++d) {
    Vec3 shift{0.0, 0.0, 0.0}, turn{0.0, 0.0, 0.0};
    if (d < 3) shift[d] = 1.0;
    if (d >= 3 && d < 6) turn[d - 3] = 1.0;
    const double scale = d == 6 ? 1.0 : 0.0;
    auto moved = [&](const Vec3& p) -> Vec3 {
      const Vec3 x = core::rotate(core::skew(turn), p);
      return {x[0] + shift[0] + scale * p[0], x[1] + shift[1] + scale * p[1],
              x[2] + shift[2] + scale * p[2]};
    };
    std::vector<Vector> blocks;
    for (const Pose3& pose : bundle.poses) {
      const Rotation back = core::transpose(pose.r);
      const Vec3 rho = core::rotate(back, moved(pose.t)), phi = core::rotate(back, turn);
      blocks.push_back({rho[0], rho[1], rho[2], phi[0], phi[1], phi[2]});
    }
    for (const Vec3& p : bundle.points) {
      const Vec3 x = moved(p);
      blocks.push_back({x[0], x[1], x[2]});
    }
    out.push_back(blocks);
  }
  return out;
}

}  // namespace slam::visual_geometry
