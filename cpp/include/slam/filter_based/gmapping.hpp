#pragma once

#include <array>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "slam/core/estimator.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

// gmapping — grid-based FastSLAM with an improved proposal and adaptive resampling
// (Grisetti, Stachniss & Burgard, IEEE T-RO 23(1), 2007). The C++ mirror of
// python/slam/filter_based/gmapping.py, operation for operation.
//
// - MAP: per cell the log-odds of grid_mapping plus the sum of the end points that fell into
//   the cell. Their mean says where in the cell the surface is.
// - LIKELIHOOD of a scan at a pose: per beam exp(−d²/2σ²), d = distance of the end point to
//   the nearest wall, capped at one cell. A wall is made of the straight segments between the
//   means of neighboring occupied cells.
// - PROPOSAL: a hill climber finds the mode of p(z|m,x)·p(x|x',u). The product is evaluated
//   on a 5×5×5 lattice around the mode, which gives a Gaussian. The new pose is drawn
//   from it, and the weight is multiplied by η, the sum over the lattice.
// - FALLBACK: if fewer than `min_match` of the beams meet a surface of the map at the mode,
//   the pose is drawn from the motion model and the weight is multiplied by p(z|m,x).
// - RESAMPLE: systematic, when N_eff < resample_threshold · M.
// - MEMORY: a map consists of tiles of 8×8 cells, shared by all particles that have not
//   changed them since they separated.
//
// The reported pose and map are those of the particle with the largest weight before
// resampling (ties: the smallest index).
//
// DRAW ORDER (part of the contract). t = 0: none. t ≥ 1: for i = 0..M−1 three gaussians,
// whichever proposal is used, then ONE uniform if the step resamples.

namespace slam::filter_based {

inline constexpr int kTile = 8;  // cells per side of a tile

// Log-odds, number of end points and their coordinate sums for kTile × kTile cells.
struct Tile {
  std::array<double, kTile * kTile> log_odds{};
  std::array<int, kTile * kTile> hits{};
  std::array<double, kTile * kTile> sum_x{};
  std::array<double, kTile * kTile> sum_y{};
};

// The points (x, y) + s·(dx, dy), 0 ≤ s ≤ 1; `square` = dx² + dy². A single point if it is 0.
struct Segment {
  double x = 0.0;
  double y = 0.0;
  double dx = 0.0;
  double dy = 0.0;
  double square = 0.0;
};

// The map of one particle. Copying it copies references to tiles, never tiles.
class TileMap {
 public:
  TileMap() = default;
  explicit TileMap(const slam::core::ScanGrid& grid);

  // Mean end point of an occupied cell, nullopt for a cell that is not occupied.
  std::optional<slam::core::Point> surface(int r, int c) const;
  // The map after one scan: +logit for the cell of an end point, −logit before it.
  TileMap updated(const slam::core::Pose& pose, const std::vector<slam::core::Point>& scan,
                  double logit) const;
  // Cells whose log-odds differ from another map, row-major. Shared tiles cannot.
  std::vector<slam::core::CellProb> changes(const TileMap& before) const;

  const slam::core::ScanGrid& grid() const { return *grid_; }
  const std::vector<std::shared_ptr<const Tile>>& tiles() const { return tiles_; }

 private:
  std::pair<size_t, size_t> index(int r, int c) const;

  const slam::core::ScanGrid* grid_ = nullptr;  // geometry only
  int columns_ = 0;                             // tiles per row
  std::vector<std::shared_ptr<const Tile>> tiles_;
};

// log p(z | m, x) of one scan in one map, up to a constant.
class ScanLikelihood {
 public:
  ScanLikelihood(const TileMap& map, const std::vector<slam::core::Point>& scan, double sigma);

  // The log-likelihood and the number of beams that end close to a surface.
  std::pair<double, int> at(const slam::core::Pose& pose);
  int beams() const { return static_cast<int>(scan_.size()); }

 private:
  const std::vector<Segment>& walls(const slam::core::Cell& cell);

  const TileMap& map_;
  const std::vector<slam::core::Point>& scan_;
  double cap_;
  double scale_;
  // Wall segments in the 3×3 block around a cell, keyed by row and column.
  std::unordered_map<long long, std::vector<Segment>> near_;
};

// Not `final`: the unit tests read the particle set through a probe subclass.
class GMapping : public slam::core::Estimator {
 public:
  explicit GMapping(slam::core::ParamSet params);

  std::string name() const override { return "gmapping"; }
  std::set<slam::core::Capability> required_capabilities() const override {
    return {slam::core::Capability::BEAM};
  }

  void update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) override;
  slam::core::EstimateResult finalize(slam::core::TraceRecorder* recorder) override;

  // Tiles the particle maps refer to, and how many of them exist in memory.
  std::pair<int, int> tile_counts() const;

 protected:
  using Triple = std::array<double, 3>;

  double log_motion(const slam::core::Pose& before, const slam::core::Twist& u,
                    const slam::core::Pose& pose) const;
  std::pair<slam::core::Pose, int> climb(const slam::core::Pose& before,
                                         const slam::core::Twist& u,
                                         ScanLikelihood& likelihood) const;
  std::pair<slam::core::Pose, double> draw(const slam::core::Pose& before,
                                           const slam::core::Twist& u,
                                           ScanLikelihood& likelihood, const Triple& eps) const;
  std::pair<slam::core::Pose, double> improved_draw(const slam::core::Pose& before,
                                                    const slam::core::Twist& u,
                                                    ScanLikelihood& likelihood,
                                                    const slam::core::Pose& mode,
                                                    const Triple& eps) const;

  int m_;
  double threshold_, sigma_xy_, sigma_theta_, sigma_hit_, min_match_;
  bool improved_;
  double search_xy_, search_theta_;
  int halvings_;
  Triple spacing_;
  double log_volume_;
  double logit_;
  slam::core::Rng rng_;
  std::vector<slam::core::Pose> particles_;
  std::vector<double> w_;
  std::vector<TileMap> maps_;

 private:
  void advance(const slam::core::Twist& u, const std::vector<slam::core::Point>& scan);
  void reweight(const std::vector<double>& log_factor);
  std::optional<std::vector<int>> resample();

  TileMap reported_;
  std::vector<slam::core::Pose> poses_;
};

}  // namespace slam::filter_based
