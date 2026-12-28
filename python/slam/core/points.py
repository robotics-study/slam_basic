"""3D points of a scenario and their descriptors (spec/data_formats.md, "3D 점").

Points are listed explicitly, drawn on the wall faces of the grid, or drawn in a box.
They are properties of the world: their substreams do not depend on the trajectory.
"""

from __future__ import annotations

from .rng import Rng, Stream, substream
from .types import DESCRIPTOR_BITS, Descriptor, PointsConfig, ScanGrid, Vec3

# Distance of a wall point from its wall. On the wall itself the wall would hide it.
WALL_OFFSET = 0.01

_Face = tuple[float, float, float, float]  # start (x, y) and direction (dx, dy) of a face


def _wall_faces(grid: ScanGrid) -> list[_Face]:
    """Faces between an occupied and a free cell, moved WALL_OFFSET into the free side.
    Row-major over the occupied cells, neighbours up, down, left, right."""
    res = grid.resolution
    reach = 0.5 * res + WALL_OFFSET
    faces: list[_Face] = []

    def free(row: int, col: int) -> bool:
        return grid.in_bounds(row, col) and not grid.occupied(row, col)

    for r in range(grid.height):
        for c in range(grid.width):
            if not grid.occupied(r, c):
                continue
            x, y = grid.cell_to_world(r, c)
            left, low = x - 0.5 * res, y - 0.5 * res
            if free(r - 1, c):
                faces.append((left, y + reach, res, 0.0))
            if free(r + 1, c):
                faces.append((left, y - reach, res, 0.0))
            if free(r, c - 1):
                faces.append((x - reach, low, 0.0, res))
            if free(r, c + 1):
                faces.append((x + reach, low, 0.0, res))
    return faces


def _between(rng: Rng, low: float, high: float) -> float:
    return low + (high - low) * rng.uniform01()


def place_points(config: PointsConfig, grid: ScanGrid, seed: int) -> tuple[Vec3, ...]:
    """World coordinates of every point; the index is the point id."""
    rng = substream(seed, Stream.WORLD)
    points = list(config.listed)
    if config.walls is not None:
        faces = _wall_faces(grid)
        if not faces:
            raise ValueError("points.walls needs a map with a wall next to free space")
        for _ in range(config.walls.count):
            x, y, dx, dy = faces[rng.below(len(faces))]
            s = rng.uniform01()
            z = _between(rng, config.walls.z_min, config.walls.z_max)
            points.append((x + s * dx, y + s * dy, z))
    if config.box is not None:
        low, high = config.box.low, config.box.high
        for _ in range(config.box.count):
            x = _between(rng, low[0], high[0])
            y = _between(rng, low[1], high[1])
            points.append((x, y, _between(rng, low[2], high[2])))
    return tuple(points)


def draw_descriptor(rng: Rng) -> Descriptor:
    """A uniformly random bit string: 8 words of 32 bits."""
    return tuple(rng.next_u64() >> 32 for _ in range(DESCRIPTOR_BITS // 32))


def place_descriptors(n_points: int, seed: int) -> tuple[Descriptor, ...]:
    rng = substream(seed, Stream.DESCRIPTOR)
    return tuple(draw_descriptor(rng) for _ in range(n_points))


def hamming(a: Descriptor, b: Descriptor) -> int:
    """Number of differing bits, the distance between binary descriptors."""
    return sum((x ^ y).bit_count() for x, y in zip(a, b, strict=True))
