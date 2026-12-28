#include "slam/core/occupancy.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <set>

#include "slam/core/geometry.hpp"

namespace slam::core {

std::vector<Cell> cells_along(const ScanGrid& grid, Point from_pt, Point to_pt) {
  const double x0 = from_pt.x;
  const double y0 = from_pt.y;
  const double dx = to_pt.x - x0;
  const double dy = to_pt.y - y0;
  const int h = grid.height();  // row index grows downward — only height enters tMax
  Cell rc = grid.world_to_cell(x0, y0);
  if (!grid.in_bounds(rc.row, rc.col)) return {};  // start off-raster: nothing exists out there
  const Cell target = grid.world_to_cell(to_pt.x, to_pt.y);
  std::vector<Cell> cells{rc};
  if (rc == target) return cells;  // degenerate segment (or same cell): the start IS the hit

  const std::array<double, 2> origin = grid.origin();
  const double ox = origin[0];
  const double oy = origin[1];
  const double res = grid.resolution();
  const double inf = std::numeric_limits<double>::infinity();
  int step_x;
  double t_max_x;
  if (dx > 0.0) {
    step_x = 1;
    t_max_x = (ox + (static_cast<double>(rc.col) + 1.0) * res - x0) / dx;
  } else if (dx < 0.0) {
    step_x = -1;
    t_max_x = (ox + static_cast<double>(rc.col) * res - x0) / dx;
  } else {
    step_x = 0;
    t_max_x = inf;
  }
  int step_y;
  double t_max_y;
  if (dy > 0.0) {
    step_y = -1;  // row index grows downward
    t_max_y = (oy + static_cast<double>(h - rc.row) * res - y0) / dy;
  } else if (dy < 0.0) {
    step_y = 1;
    t_max_y = (oy + static_cast<double>(h - 1 - rc.row) * res - y0) / dy;
  } else {
    step_y = 0;
    t_max_y = inf;
  }
  const double delta_x = dx != 0.0 ? res / std::abs(dx) : inf;
  const double delta_y = dy != 0.0 ? res / std::abs(dy) : inf;

  while (true) {
    if (t_max_x < t_max_y) {
      rc.col += step_x;
      t_max_x += delta_x;
    } else {
      rc.row += step_y;
      t_max_y += delta_y;
    }
    if (!grid.in_bounds(rc.row, rc.col)) return cells;  // left the raster — last cell absorbs
    cells.push_back(rc);
    if (rc == target) return cells;
  }
}

std::vector<CellProb> add_scan(std::vector<double>& field, const ScanGrid& grid, const Pose& pose,
                               const std::vector<Point>& scan, double logit) {
  const auto width = static_cast<size_t>(grid.width());
  std::set<size_t> touched;  // row-major indices
  for (const Point& z : scan) {
    const std::vector<Cell> cells =
        cells_along(grid, Point{pose.x, pose.y}, robot_to_world(z, pose));
    for (size_t i = 0; i < cells.size(); ++i) {
      const size_t at = static_cast<size_t>(cells[i].row) * width + static_cast<size_t>(cells[i].col);
      field[at] += i + 1 == cells.size() ? logit : -logit;
      touched.insert(at);
    }
  }
  std::vector<CellProb> out;
  for (size_t at : touched) {
    out.push_back(CellProb{static_cast<int>(at / width), static_cast<int>(at % width), field[at]});
  }
  return out;
}

}  // namespace slam::core
