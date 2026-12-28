#include "slam/graph_based/spa.hpp"

#include <utility>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"

namespace slam::graph_based {

using namespace slam::core;

Spa::Spa(ParamSet params)
    : Estimator(std::move(params)),
      graph_({params_.get_float("x0"), params_.get_float("y0"),
              params_.get_float("theta_deg") * (kPi / 180.0)},
             pose_information(params_.get_float("sigma_xy"), params_.get_float("sigma_theta")),
             pose_information(params_.get_float("loop_sigma_xy"),
                              params_.get_float("loop_sigma_theta"))) {
  options_.method = params_.get_string("method") == "lm" ? Method::LevenbergMarquardt
                                                         : Method::GaussNewton;
  options_.max_iterations = params_.get_int("max_iterations");
  options_.step_tolerance = params_.get_float("step_tolerance");
  options_.lambda_init = params_.get_float("lambda_init");
}

void Spa::update(const Step& step, TraceRecorder* recorder) { graph_.add_step(step, recorder); }

EstimateResult Spa::finalize(TraceRecorder* recorder) {
  const Result result = optimize(graph_.variables(), graph_.residuals(), options_);
  if (recorder != nullptr) graph_.emit_iterates(result.history, *recorder);
  EstimateResult out;
  out.poses = graph_.poses_of(result.state);
  return out;
}

}  // namespace slam::graph_based
