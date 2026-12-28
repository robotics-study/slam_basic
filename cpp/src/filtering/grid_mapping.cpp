#include "slam/filtering/grid_mapping.hpp"

#include <cmath>
#include <utility>

#include "slam/core/geometry.hpp"
#include "slam/core/occupancy.hpp"

// Bit-identical mirror of the Python module. log binds directly to libSystem's
// scalar log (no pair fold exists for it — see core/libm.hpp); floor inside
// world_to_cell is a hardware instruction in both languages. Every float op below
// rounds exactly where its Python line does: individual multiply/add/subtract, no
// fusion (-ffp-contract=off).

namespace slam::filtering {

using slam::core::CellProb;
using slam::core::EstimateResult;
using slam::core::kPi;
using slam::core::Pose;
using slam::core::ScanGrid;
using slam::core::Step;
using slam::core::TraceRecorder;

GridMapping::GridMapping(slam::core::ParamSet params)
    : slam::core::Estimator(std::move(params)) {
  const double p_hit = params_.get_float("p_hit");
  x0_ = params_.get_float("x0");
  y0_ = params_.get_float("y0");
  theta_deg_ = params_.get_float("theta_deg");
  // The single log-odds increment magnitude (symmetric model, header docstring).
  logit_ = std::log(p_hit / (1.0 - p_hit));
}

void GridMapping::update(const Step& step, TraceRecorder* recorder) {
  const ScanGrid& grid = *episode_->grid;
  if (!initialized_) {  // first update: allocate on the ground-truth raster
    field_.assign(static_cast<size_t>(grid.height()) * static_cast<size_t>(grid.width()), 0.0);
    initialized_ = true;
  }

  Pose pose;
  if (!step.has_odom) {  // t = 0 — the declared anchor IS the pose
    pose = Pose{x0_, y0_, theta_deg_ * (kPi / 180.0)};  // == Python math.radians
  } else {
    pose = slam::core::pose_compose(poses_.back(), step.odom);
  }
  poses_.push_back(pose);

  if (step.has_scan) {
    const std::vector<CellProb> touched =
        slam::core::add_scan(field_, grid, pose, step.scan, logit_);
    if (recorder != nullptr) {
      recorder->pose_estimated(step.t, pose);
      recorder->map_updated(step.t, touched);
    }
    return;
  }
  if (recorder != nullptr) {  // no scan (impossible on beam scenarios, handled anyway)
    recorder->pose_estimated(step.t, pose);
  }
}

EstimateResult GridMapping::finalize(TraceRecorder* /*recorder*/) {
  EstimateResult result;
  result.poses = poses_;
  result.has_grid = true;
  result.grid.resolution = episode_->grid->resolution();
  result.grid.origin = episode_->grid->origin();
  result.grid.height = episode_->grid->height();
  result.grid.width = episode_->grid->width();
  result.grid.log_odds = field_;
  return result;
}

}  // namespace slam::filtering
