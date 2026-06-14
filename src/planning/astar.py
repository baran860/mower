"""Grid based A* search used by the local planner."""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math

from .occupancy_grid import FREE, OCCUPIED, OccupancyGridMap


@dataclass(slots=True)
class AStarResult:
    cells: list[tuple[int, int]]
    cost: float
    expanded: int


class AStarPlanner:
    def __init__(self, allow_diagonal: bool = True) -> None:
        self.allow_diagonal = allow_diagonal

    def plan(
        self,
        grid: OccupancyGridMap,
        start: tuple[int, int],
        goal: tuple[int, int],
        allowed_mask: set[tuple[int, int]] | None = None,
    ) -> AStarResult:
        if start == goal:
            return AStarResult([start], 0.0, 0)

        def heuristic(a: tuple[int, int], b: tuple[int, int]) -> float:
            return math.hypot(a[0] - b[0], a[1] - b[1])

        neighbors_4 = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        neighbors_8 = neighbors_4 + [(-1, -1), (-1, 1), (1, -1), (1, 1)]
        neighbors = neighbors_8 if self.allow_diagonal else neighbors_4

        open_heap: list[tuple[float, float, tuple[int, int]]] = []
        heapq.heappush(open_heap, (heuristic(start, goal), 0.0, start))
        came_from: dict[tuple[int, int], tuple[int, int]] = {}
        g_score: dict[tuple[int, int], float] = {start: 0.0}
        visited: set[tuple[int, int]] = set()
        expanded = 0

        def passable(cell: tuple[int, int]) -> bool:
            r, c = cell
            if not (0 <= r < grid.rows and 0 <= c < grid.cols):
                return False
            if allowed_mask is not None and cell not in allowed_mask:
                return False
            return grid.cells[r][c] != OCCUPIED

        while open_heap:
            _, current_g, current = heapq.heappop(open_heap)
            if current in visited:
                continue
            visited.add(current)
            expanded += 1

            if current == goal:
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                path.reverse()
                return AStarResult(path, current_g, expanded)

            for dr, dc in neighbors:
                nxt = (current[0] + dr, current[1] + dc)
                if not passable(nxt):
                    continue
                step_cost = math.hypot(dr, dc)
                tentative = g_score[current] + step_cost
                if tentative < g_score.get(nxt, float("inf")):
                    came_from[nxt] = current
                    g_score[nxt] = tentative
                    priority = tentative + heuristic(nxt, goal)
                    heapq.heappush(open_heap, (priority, tentative, nxt))

        return AStarResult([], float("inf"), expanded)
