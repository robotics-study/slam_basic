"""Shared test helpers: repo paths + small in-memory grids."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from slam.core.alignment import Floats, Ints
from slam.maps.occupancy_grid import OccupancyGrid2D

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO_ROOT / "configs"
SCENARIO_DIR = REPO_ROOT / "maps" / "scenarios"


def config(algo: str) -> Path:
    found = sorted(CONFIG_DIR.rglob(f"{algo}.yaml"))
    assert len(found) == 1, f"expected exactly one configs/<section>/{algo}.yaml"
    return found[0]


def grid_from(rows: list[str], resolution: float = 1.0) -> OccupancyGrid2D:
    """Build a grid from ascii rows: '.' = free (255), '#' = occupied (0)."""
    pixels = np.array(
        [[255 if ch == "." else 0 for ch in row] for row in rows], dtype=np.uint16
    )
    return OccupancyGrid2D(pixels=pixels, resolution=resolution, origin=(0.0, 0.0))


def square_room(rings: int = 8, columns: int = 180) -> tuple[Floats, Ints, Ints]:
    """Returns of a sensor in the middle of a square room of 6 x 6 m, 1 m above its floor,
    ring by ring from -30 to 20 degrees. Rays that leave above 2 m are dropped."""
    points, ring, column = [], [], []
    for c in range(columns):
        angle = 2.0 * math.pi * (c + 0.5) / columns
        x, y = math.cos(angle), math.sin(angle)
        for r in range(rings):
            z = math.tan(math.radians(-30.0 + 50.0 * r / (rings - 1)))
            wall = 3.0 / max(abs(x), abs(y))
            distance = min(wall, 1.0 / -z) if z < 0.0 else wall
            if z * distance <= 2.0:
                points.append((distance * x, distance * y, distance * z))
                ring.append(r)
                column.append(c)
    return np.array(points), np.array(ring), np.array(column)
