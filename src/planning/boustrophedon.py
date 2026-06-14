"""Coverage planning helpers.

The implementation follows the boustrophedon idea in a pragmatic simulator-friendly
form: the mowing polygon is sampled row by row, producing a serpentine "wężyk"
path that stays inside the selected area and avoids occupied cells.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from .occupancy_grid import FREE, OCCUPIED, OccupancyGridMap


@dataclass(slots=True)
class CoverageStripe:
    row: int
    cells: list[tuple[int, int]]


def point_in_polygon(x: float, y: float, polygon: list[tuple[float, float]]) -> bool:
    inside = False
    n = len(polygon)
    if n < 3:
        return False
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if ((y1 > y) != (y2 > y)) and (x < (x2 - x1) * (y - y1) / ((y2 - y1) + 1e-12) + x1):
            inside = not inside
    return inside


def polygon_mask(grid: OccupancyGridMap, polygon: list[tuple[float, float]]) -> set[tuple[int, int]]:
    cells: set[tuple[int, int]] = set()
    for r in range(grid.rows):
        for c in range(grid.cols):
            x, y = grid.cell_to_world_center(r, c)
            if point_in_polygon(x, y, polygon):
                cells.add((r, c))
    return cells


def build_serpentine_stripes(
    grid: OccupancyGridMap,
    polygon: list[tuple[float, float]],
    lane_spacing_cells: int = 2,
) -> list[CoverageStripe]:
    mask = polygon_mask(grid, polygon)
    if not mask:
        return []

    rows = sorted({r for r, _ in mask})
    start = rows[0]
    stop = rows[-1]
    stripes: list[CoverageStripe] = []

    for idx, r in enumerate(range(start, stop + 1, max(1, lane_spacing_cells))):
        cells_in_row = [
            (r, c)
            for c in range(grid.cols)
            if (r, c) in mask and grid.cells[r][c] != OCCUPIED
        ]
        if not cells_in_row:
            continue
        cells_in_row.sort(key=lambda cell: cell[1])
        if idx % 2 == 1:
            cells_in_row.reverse()
        stripes.append(CoverageStripe(row=r, cells=cells_in_row))

    return stripes


def stripes_to_waypoints(grid: OccupancyGridMap, stripes: list[CoverageStripe]) -> list[tuple[float, float]]:
    waypoints: list[tuple[float, float]] = []
    for stripe in stripes:
        # Use every cell center as a candidate point. The local planner will turn these
        # into a collision-free path between stripes if obstacles appear dynamically.
        for r, c in stripe.cells:
            waypoints.append(grid.cell_to_world_center(r, c))
    return waypoints
