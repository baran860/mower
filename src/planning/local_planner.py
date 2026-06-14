"""Local planner interface with an A* implementation.

The module keeps the public API stable so that a D* Lite implementation can be
swapped in later without touching the mission manager or UI layer.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from .astar import AStarPlanner
from .boustrophedon import point_in_polygon, polygon_mask
from .occupancy_grid import OccupancyGridMap


@dataclass(slots=True)
class LocalPlanResult:
    path: list[tuple[float, float]]
    expanded: int
    cost: float


class LocalPlanner:
    def plan(
        self,
        start: tuple[float, float],
        goal: tuple[float, float],
        occupancy_grid: OccupancyGridMap,
        allowed_polygon: list[tuple[float, float]] | None = None,
    ) -> LocalPlanResult:
        raise NotImplementedError


class AStarLocalPlanner(LocalPlanner):
    def __init__(self) -> None:
        self.astar = AStarPlanner(allow_diagonal=True)

    def plan(
        self,
        start: tuple[float, float],
        goal: tuple[float, float],
        occupancy_grid: OccupancyGridMap,
        allowed_polygon: list[tuple[float, float]] | None = None,
    ) -> LocalPlanResult:
        start_cell = occupancy_grid.world_to_cell(*start)
        goal_cell = occupancy_grid.world_to_cell(*goal)
        if start_cell is None or goal_cell is None:
            return LocalPlanResult([], 0, float("inf"))

        allowed_mask = polygon_mask(occupancy_grid, allowed_polygon) if allowed_polygon else None
        result = self.astar.plan(occupancy_grid, start_cell, goal_cell, allowed_mask)
        if not result.cells:
            return LocalPlanResult([], result.expanded, result.cost)

        path = [occupancy_grid.cell_to_world_center(r, c) for r, c in result.cells]
        return LocalPlanResult(path=path, expanded=result.expanded, cost=result.cost)


class DStarLiteLocalPlanner(LocalPlanner):
    """Placeholder adapter for a later D* Lite implementation."""

    def __init__(self) -> None:
        self._delegate = AStarLocalPlanner()

    def plan(
        self,
        start: tuple[float, float],
        goal: tuple[float, float],
        occupancy_grid: OccupancyGridMap,
        allowed_polygon: list[tuple[float, float]] | None = None,
    ) -> LocalPlanResult:
        return self._delegate.plan(start, goal, occupancy_grid, allowed_polygon)
