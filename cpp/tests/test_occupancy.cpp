// The walk of a beam through the grid cells, the mirror of python/tests/test_occupancy.py.

#include <vector>

#include <gtest/gtest.h>

#include "slam/core/occupancy.hpp"
#include "test_util.hpp"

using slam::core::Cell;
using slam::core::cells_along;
using slam::core::Point;

namespace {

// Assert a walk result equals the expected (row, col) list, element by element.
void expect_cells(const std::vector<Cell>& got, const std::vector<std::array<int, 2>>& want) {
  ASSERT_EQ(got.size(), want.size());
  for (size_t i = 0; i < want.size(); ++i) {
    EXPECT_EQ(got[i].row, want[i][0]) << "cell " << i;
    EXPECT_EQ(got[i].col, want[i][1]) << "cell " << i;
  }
}

}  // namespace

TEST(Occupancy, CellsAlongWalkRules) {
  // The walk mirrors raycast's DDA on the raw segment vector: an axis with zero
  // delta never steps, a tMax tie takes Y, and a degenerate segment is just its own
  // cell (the start IS the hit). All-free 2x2 — this pins pure walk geometry.
  slam::maps::OccupancyGrid2D grid = slam::test::make_grid({"..", ".."});

  // Due east from (0.5, 0.5): dy == 0 → y never steps; stops ON the target cell.
  expect_cells(cells_along(grid, Point{0.5, 0.5}, Point{1.5, 0.5}), {{1, 0}, {1, 1}});
  // Due north: dx == 0 → x never steps.
  expect_cells(cells_along(grid, Point{0.5, 0.5}, Point{0.5, 1.5}), {{1, 0}, {0, 0}});
  // Exact diagonal from the cell center: tMaxX == tMaxY at the shared corner and
  // the tie takes Y — the middle cell is (0, 0) (row index grows downward), NOT
  // (1, 1); a wrong tie rule would pin [(1,0),(1,1),(0,1)] here.
  expect_cells(cells_along(grid, Point{0.5, 0.5}, Point{1.5, 1.5}), {{1, 0}, {0, 0}, {0, 1}});
  // Degenerate: the endpoint sits in the start cell — that cell IS the hit.
  expect_cells(cells_along(grid, Point{0.5, 0.5}, Point{0.75, 0.25}), {{1, 0}});
  // A segment starting off-raster updates nothing (impossible with an exact pose,
  // but the walk's contract is explicit about it).
  expect_cells(cells_along(grid, Point{5.0, 5.0}, Point{0.5, 0.5}), {});
}
