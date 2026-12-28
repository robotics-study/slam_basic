#include "slam/graph_based/sliding_window.hpp"

#include <algorithm>
#include <memory>
#include <set>
#include <stdexcept>
#include <utility>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"

namespace slam::graph_based {

using core::Evaluation;
using core::Matrix;
using core::Pose;
using core::Residual;
using core::Variable;
using core::Vector;

namespace {

bool contains(const std::vector<int>& keys, int v) {
  return std::find(keys.begin(), keys.end(), v) != keys.end();
}

int size_of(const Vector& v) { return static_cast<int>(v.size()); }

}  // namespace

Vector difference(const Vector& value, const Vector& origin) {
  Vector out(value.size());
  for (size_t k = 0; k < value.size(); ++k) out[k] = value[k] - origin[k];
  if (out.size() == 3) out[2] = core::wrap(out[2]);
  return out;
}

Residual prior_as_residual(const Prior& prior) {
  const int rows = static_cast<int>(prior.a.size());
  Matrix identity = core::zeros(rows, rows);
  for (int r = 0; r < rows; ++r) identity[r][r] = 1.0;
  // Shared, because the solver copies residuals and the matrix does not change.
  const auto shared = std::make_shared<const Prior>(prior);
  const auto evaluate = [shared, rows](const std::vector<Vector>& x) {
    const Prior& p = *shared;
    Vector delta;
    for (size_t k = 0; k < x.size(); ++k) {
      const Vector d = difference(x[k], p.at[k]);
      delta.insert(delta.end(), d.begin(), d.end());
    }
    Evaluation out;
    for (int r = 0; r < rows; ++r) {
      double s = p.e[r];
      for (size_t c = 0; c < delta.size(); ++c) s += p.a[r][c] * delta[c];
      out.e.push_back(s);
    }
    int start = 0;
    for (const Vector& value : x) {
      Matrix j = core::zeros(rows, size_of(value));
      for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < size_of(value); ++c) j[r][c] = p.a[r][start + c];
      }
      out.jacobians.push_back(std::move(j));
      start += size_of(value);
    }
    return out;
  };
  return {prior.keys, std::move(identity), evaluate};
}

Prior marginalize(const std::vector<Residual>& residuals, const std::vector<Vector>& state,
                  int gone) {
  std::set<int> others;
  for (const Residual& res : residuals) others.insert(res.keys.begin(), res.keys.end());
  others.erase(gone);
  std::vector<int> all{gone};
  all.insert(all.end(), others.begin(), others.end());
  std::map<int, int> offset;
  int size = 0;
  for (int v : all) {
    offset[v] = size;
    size += size_of(state[v]);
  }
  Matrix a;
  Vector b;
  for (const Residual& res : residuals) {
    std::vector<Vector> x;
    for (int k : res.keys) x.push_back(state[k]);
    const auto [e, jacobians] = res.evaluate(x);
    const auto low = core::cholesky(res.information);
    if (!low) {
      throw std::invalid_argument("sliding window: the information of a residual is singular");
    }
    const int n = size_of(e);
    // Omega = L L^T, so the whitened rows are L^T J and L^T e.
    for (int r = 0; r < n; ++r) {
      Vector row(size, 0.0);
      for (size_t k = 0; k < res.keys.size(); ++k) {
        for (int c = 0; c < size_of(state[res.keys[k]]); ++c) {
          double s = 0.0;
          for (int m = r; m < n; ++m) s += (*low)[m][r] * jacobians[k][m][c];
          row[offset[res.keys[k]] + c] = s;
        }
      }
      double s = 0.0;
      for (int m = r; m < n; ++m) s += (*low)[m][r] * e[m];
      a.push_back(std::move(row));
      b.push_back(s);
    }
  }
  // The reflections need at least as many rows as columns. Zero rows say nothing.
  while (static_cast<int>(a.size()) < size) {
    a.push_back(Vector(size, 0.0));
    b.push_back(0.0);
  }
  const auto [upper, qtb] = core::householder_qr(a, b);
  const int first = size_of(state[gone]);
  Prior prior;
  prior.keys.assign(others.begin(), others.end());
  for (int r = first; r < size; ++r) {
    prior.a.emplace_back(upper[r].begin() + first, upper[r].end());
    prior.e.push_back(qtb[r]);
  }
  for (int v : others) prior.at.push_back(state[v]);
  return prior;
}

Residual held(const Residual& residual, std::vector<std::optional<Vector>> points) {
  const auto evaluate = [inner = residual.evaluate,
                         points = std::move(points)](const std::vector<Vector>& x) {
    std::vector<Vector> at = x;
    for (size_t k = 0; k < x.size(); ++k) {
      if (points[k]) at[k] = *points[k];
    }
    return Evaluation{inner(x).e, inner(at).jacobians};
  };
  return {residual.keys, residual.information, evaluate};
}

SlidingWindow::SlidingWindow(WindowSettings settings) : settings_(std::move(settings)) {
  if (settings_.window < 2) {
    throw std::invalid_argument("sliding window: a window has at least 2 poses");
  }
}

Frame SlidingWindow::update(const core::Step& step) {
  const int number = static_cast<int>(values_.size());
  Pose pose = settings_.start;
  if (!step.has_odom) {
    residuals_.push_back(core::prior_residual(number, pose, settings_.prior));
  } else {
    const int last = window_.back();
    pose = core::pose_compose(core::to_pose(values_[last]), step.odom);
    residuals_.push_back(core::between_residual(last, number, step.odom, settings_.motion));
  }
  values_.push_back({pose.x, pose.y, pose.theta});
  window_.push_back(number);
  for (const core::LandmarkObs& z : step.obs) {
    auto slot =
        std::find_if(slots_.begin(), slots_.end(), [&](const Slot& s) { return s.id == z.id; });
    if (slot == slots_.end()) {
      const core::Point local{z.range * core::libm_cos(z.bearing),
                              z.range * core::libm_sin(z.bearing)};
      const core::Point world = core::robot_to_world(local, pose);
      slot = slots_.insert(slots_.end(), {z.id, static_cast<int>(values_.size())});
      values_.push_back({world.x, world.y});
    }
    residuals_.push_back(core::bearing_range_residual(number, slot->variable, z.range, z.bearing,
                                                      settings_.sensor));
  }
  if (static_cast<int>(window_.size()) > settings_.window) drop_oldest();
  return solve();
}

std::vector<Residual> SlidingWindow::linearized() const {
  if (points_.empty()) return residuals_;
  std::vector<Residual> out;
  for (const Residual& r : residuals_) {
    std::vector<std::optional<Vector>> at;
    for (int k : r.keys) {
      const auto found = points_.find(k);
      at.push_back(found == points_.end() ? std::nullopt : std::optional(found->second));
    }
    out.push_back(held(r, std::move(at)));
  }
  return out;
}

void SlidingWindow::drop_oldest() {
  const int gone = window_.front();
  window_.erase(window_.begin());
  std::vector<Residual> touching;
  for (Residual& r : linearized()) {
    if (contains(r.keys, gone)) touching.push_back(std::move(r));
  }
  std::erase_if(residuals_, [&](const Residual& r) { return contains(r.keys, gone); });
  if (settings_.strategy == Strategy::Fixed) {
    anchor_ = window_.front();
    std::erase_if(slots_, [&](const Slot& s) {
      return std::none_of(residuals_.begin(), residuals_.end(),
                          [&](const Residual& r) { return contains(r.keys, s.variable); });
    });
    return;
  }
  const Prior prior = marginalize(touching, values_, gone);
  residuals_.push_back(prior_as_residual(prior));
  if (settings_.strategy == Strategy::FirstEstimates) {
    points_.erase(gone);
    for (size_t k = 0; k < prior.keys.size(); ++k) points_.try_emplace(prior.keys[k], prior.at[k]);
  }
}

Frame SlidingWindow::solve() {
  std::vector<int> free = window_;
  for (const Slot& s : slots_) free.push_back(s.variable);
  std::map<int, int> number;
  for (size_t k = 0; k < free.size(); ++k) number[free[k]] = static_cast<int>(k);
  std::vector<Variable> variables;
  for (int v : window_) {
    variables.push_back(core::pose_variable(core::to_pose(values_[v]), anchor_ == v));
  }
  for (const Slot& s : slots_) {
    variables.push_back(core::point_variable(values_[s.variable][0], values_[s.variable][1]));
  }
  std::vector<Residual> residuals = linearized();
  for (Residual& r : residuals) {
    for (int& k : r.keys) k = number.at(k);
  }
  core::Options options;
  options.method = core::Method::GaussNewton;
  options.max_iterations = settings_.max_iterations;
  options.step_tolerance = settings_.step_tolerance;
  const core::Result result = core::optimize(variables, residuals, options);
  for (size_t k = 0; k < free.size(); ++k) values_[free[k]] = result.state[k];
  const auto factor = core::factorize(core::build_system(variables, residuals, result.state));
  if (!factor) {
    throw std::invalid_argument("sliding window: the measurements do not determine the window");
  }
  Frame frame;
  for (int v : window_) frame.poses.push_back(core::to_pose(values_[v]));
  for (const Slot& s : slots_) {
    frame.landmarks[s.id] = {values_[s.variable][0], values_[s.variable][1]};
  }
  const int newest = static_cast<int>(window_.size()) - 1;
  frame.covariance = factor->covariance(newest, newest);
  frame.iterations = static_cast<int>(result.history.size()) - 1;
  return frame;
}

}  // namespace slam::graph_based
