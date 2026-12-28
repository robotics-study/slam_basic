"""The walk of a beam through the grid cells."""

from conftest import grid_from

from slam.core.occupancy import cells_along


def test_cells_along_walk_rules() -> None:
    """The walk mirrors raycast's DDA on the raw segment vector: an axis with zero
    delta never steps, a tMax tie takes Y, and a degenerate segment is just its own
    cell (the start IS the hit)."""
    grid = grid_from(["..", ".."])  # all free — this pins pure walk geometry

    # Due east from (0.5, 0.5): dy == 0 → y never steps; stops ON the target cell.
    assert cells_along(grid, (0.5, 0.5), (1.5, 0.5)) == [(1, 0), (1, 1)]
    # Due north: dx == 0 → x never steps.
    assert cells_along(grid, (0.5, 0.5), (0.5, 1.5)) == [(1, 0), (0, 0)]
    # Exact diagonal from the cell center: tMaxX == tMaxY at the shared corner and
    # the tie takes Y — the middle cell is (0, 0) (row index grows downward), NOT
    # (1, 1); a wrong tie rule would pin [(1,0),(1,1),(0,1)] here.
    assert cells_along(grid, (0.5, 0.5), (1.5, 1.5)) == [(1, 0), (0, 0), (0, 1)]
    # Degenerate: the endpoint sits in the start cell — that cell IS the hit.
    assert cells_along(grid, (0.5, 0.5), (0.75, 0.25)) == [(1, 0)]
    # A segment starting off-raster updates nothing (impossible with an exact pose,
    # but the walk's contract is explicit about it).
    assert cells_along(grid, (5.0, 5.0), (0.5, 0.5)) == []
