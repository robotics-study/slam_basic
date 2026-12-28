#include "slam/graph_based/robust_backend.hpp"

#include <algorithm>
#include <memory>
#include <utility>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"
#include "slam/graph_based/robust_loss.hpp"

namespace slam::graph_based {

using namespace slam::core;

namespace {

Matrix covariance_of(double sigma_xy, double sigma_theta) {
  return diagonal({sigma_xy * sigma_xy, sigma_xy * sigma_xy, sigma_theta * sigma_theta});
}

WeightFn per_loop(std::function<double(double)> weight) {
  return [weight = std::move(weight)](int, const Vector& chi2) {
    Vector out;
    for (double c : chi2) out.push_back(weight(c));
    return out;
  };
}

Vector retract_switch(const Vector& value, const Vector& delta) {
  return {std::min(1.0, std::max(0.0, value[0] + delta[0]))};
}

Residual switched_residual(const Loop& loop, int slot, const Matrix& information) {
  return {{loop.i, loop.j, slot}, information, [d = loop.d](const std::vector<Vector>& x) {
            const Vector e = between_error(x[0], x[1], d);
            const double s = x[2][0];
            Evaluation out;
            out.jacobians = between_jacobians(x[0], x[1]);
            for (Matrix& block : out.jacobians) {
              for (Vector& row : block) {
                for (double& v : row) v = s * v;
              }
            }
            Matrix by_switch;
            for (double v : e) {
              out.e.push_back(s * v);
              by_switch.push_back({v});
            }
            out.jacobians.push_back(by_switch);
            return out;
          }};
}

Residual switch_prior(int slot, double information) {
  return {{slot}, {{information}}, [](const std::vector<Vector>& x) -> Evaluation {
            return {{1.0 - x[0][0]}, {Matrix{{-1.0}}}};
          }};
}

}  // namespace

RobustBackend::RobustBackend(ParamSet params)
    : Estimator(std::move(params)),
      graph_({params_.get_float("x0"), params_.get_float("y0"),
              params_.get_float("theta_deg") * (kPi / 180.0)},
             pose_information(params_.get_float("sigma_xy"), params_.get_float("sigma_theta")),
             pose_information(params_.get_float("loop_sigma_xy"),
                              params_.get_float("loop_sigma_theta"))),
      odometry_covariance_(
          covariance_of(params_.get_float("sigma_xy"), params_.get_float("sigma_theta"))),
      loop_information_(pose_information(params_.get_float("loop_sigma_xy"),
                                         params_.get_float("loop_sigma_theta"))),
      loop_covariance_(covariance_of(params_.get_float("loop_sigma_xy"),
                                     params_.get_float("loop_sigma_theta"))),
      method_(params_.get_string("method")),
      threshold_(params_.get_float("threshold")),
      null_weight_(params_.get_float("null_weight")),
      null_scale_(params_.get_float("null_scale")) {
  options_.method = Method::GaussNewton;
  options_.max_iterations = params_.get_int("max_iterations");
  options_.step_tolerance = params_.get_float("step_tolerance");
}

void RobustBackend::update(const Step& step, TraceRecorder* recorder) {
  graph_.add_step(step, recorder);
  if (step.has_odom) odometry_.push_back(step.odom);
  for (const LoopClosure& closure : step.loops) loops_.push_back({closure.i, step.t, closure.d});
}

EstimateResult RobustBackend::finalize(TraceRecorder* recorder) {
  if (method_ == "switchable") return solve_switchable(recorder);
  const Result result =
      optimize(graph_.variables(), graph_.residuals(), options_, on_loops(loop_weights()));
  if (recorder != nullptr) {
    graph_.emit_iterates(result.history, *recorder, [this](const Iteration& iteration) {
      Vector out;
      for (int k : graph_.loops()) out.push_back(iteration.weights[static_cast<size_t>(k)]);
      return out;
    });
  }
  EstimateResult out;
  out.poses = graph_.poses_of(result.state);
  return out;
}

WeightFn RobustBackend::loop_weights() const {
  const double threshold = threshold_;
  if (method_ == "huber") return per_loop([=](double c) { return huber(c, threshold); });
  if (method_ == "cauchy") return per_loop([=](double c) { return cauchy(c, threshold); });
  if (method_ == "dcs") {
    return per_loop([=](double c) { return dynamic_covariance_scaling(c, threshold); });
  }
  if (method_ == "max_mixture") {
    return per_loop(
        [w = null_weight_, s = null_scale_](double c) { return max_mixture(c, w, s); });
  }
  if (method_ == "gnc") {
    // Shared because std::function copies its target and the schedule is one state.
    auto gnc = std::make_shared<GraduatedNonConvexity>(threshold);
    return [gnc](int k, const Vector& chi2) { return gnc->weights(k, chi2); };
  }
  if (method_ == "pcm") {
    Odometry odometry(odometry_, odometry_covariance_);
    Vector fixed(loops_.size(), 0.0);
    for (int k : consistent_set(loops_, odometry, loop_covariance_, threshold)) {
      fixed[static_cast<size_t>(k)] = 1.0;
    }
    return [fixed](int, const Vector&) { return fixed; };
  }
  return per_loop([](double) { return 1.0; });
}

WeightFn RobustBackend::on_loops(WeightFn of_loops) const {
  return [loops = graph_.loops(), of_loops = std::move(of_loops)](int k, const Vector& chi2) {
    Vector mine;
    for (int index : loops) mine.push_back(chi2[static_cast<size_t>(index)]);
    const Vector w = of_loops(k, mine);
    Vector out(chi2.size(), 1.0);
    for (size_t i = 0; i < loops.size(); ++i) out[static_cast<size_t>(loops[i])] = w[i];
    return out;
  };
}

EstimateResult RobustBackend::solve_switchable(TraceRecorder* recorder) const {
  const int n = graph_.size();
  std::vector<Variable> variables = graph_.variables();
  std::vector<Residual> residuals = graph_.residuals();
  for (size_t slot = 0; slot < loops_.size(); ++slot) {
    const int index = n + static_cast<int>(slot);
    variables.push_back({{1.0}, 1, retract_switch, false});
    residuals[static_cast<size_t>(graph_.loops()[slot])] =
        switched_residual(loops_[slot], index, loop_information_);
    residuals.push_back(switch_prior(index, threshold_));
  }
  // A switch touches one loop closure only, so eliminating the switches first adds no
  // fill-in beyond the edges the graph already has.
  std::vector<int> switches_first;
  for (int v = n; v < static_cast<int>(variables.size()); ++v) switches_first.push_back(v);
  for (int v = 1; v < n; ++v) switches_first.push_back(v);
  Options options = options_;
  options.order = switches_first;
  const Result result = optimize(variables, residuals, options);
  if (recorder != nullptr) {
    graph_.emit_iterates(result.history, *recorder, [n](const Iteration& iteration) {
      Vector out;
      for (size_t k = static_cast<size_t>(n); k < iteration.state.size(); ++k) {
        out.push_back(iteration.state[k][0] * iteration.state[k][0]);
      }
      return out;
    });
  }
  EstimateResult out;
  out.poses = graph_.poses_of(result.state);
  return out;
}

}  // namespace slam::graph_based
