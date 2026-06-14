"""Occupancy grid map representation used by the robot."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import json
import math

import pygame

from ..config import CONFIG

UNKNOWN = -1
FREE = 0
OCCUPIED = 1


@dataclass
class OccupancyGridMap:
    width_px: int = CONFIG.world_width
    height_px: int = CONFIG.world_height
    cell_size: int = CONFIG.grid_cell_size
    cells: list[list[int]] = field(init=False)

    def __post_init__(self) -> None:
        self.cols = math.ceil(self.width_px / self.cell_size)
        self.rows = math.ceil(self.height_px / self.cell_size)
        self.cells = [[UNKNOWN for _ in range(self.cols)] for _ in range(self.rows)]

    def world_to_cell(self, x: float, y: float) -> tuple[int, int] | None:
        c = int(x // self.cell_size)
        r = int(y // self.cell_size)
        if 0 <= c < self.cols and 0 <= r < self.rows:
            return r, c
        return None

    def cell_to_world_center(self, r: int, c: int) -> tuple[float, float]:
        return (c + 0.5) * self.cell_size, (r + 0.5) * self.cell_size

    def set_cell(self, r: int, c: int, value: int) -> None:
        if 0 <= r < self.rows and 0 <= c < self.cols:
            self.cells[r][c] = value

    def is_occupied(self, r: int, c: int) -> bool:
        return 0 <= r < self.rows and 0 <= c < self.cols and self.cells[r][c] == OCCUPIED

    def update_from_scan(self, origin: tuple[float, float], hit_point: tuple[float, float], hit: bool) -> None:
        start = self.world_to_cell(*origin)
        end = self.world_to_cell(*hit_point)
        if start is None:
            return
        path = self._bresenham(start[1], start[0], end[1], end[0] if end else start[0])
        for c, r in path[:-1]:
            self.set_cell(r, c, FREE)
        if hit and end is not None:
            self.set_cell(end[0], end[1], OCCUPIED)

    def update_ray(self, origin: tuple[float, float], angle: float, distance: float, hit: bool) -> None:
        ox, oy = origin
        end_x = ox + math.cos(angle) * distance
        end_y = oy + math.sin(angle) * distance
        start = self.world_to_cell(ox, oy)
        end = self.world_to_cell(end_x, end_y)
        if start is None or end is None:
            return
        cells = self._bresenham(start[1], start[0], end[1], end[0])
        if not cells:
            return
        for c, r in cells[:-1]:
            self.set_cell(r, c, FREE)
        last_c, last_r = cells[-1]
        self.set_cell(last_r, last_c, OCCUPIED if hit else FREE)

    def mark_circle(self, x: float, y: float, radius: float, value: int = OCCUPIED) -> None:
        min_c = max(0, int((x - radius) // self.cell_size) - 1)
        max_c = min(self.cols - 1, int((x + radius) // self.cell_size) + 1)
        min_r = max(0, int((y - radius) // self.cell_size) - 1)
        max_r = min(self.rows - 1, int((y + radius) // self.cell_size) + 1)
        radius_sq = radius * radius
        for r in range(min_r, max_r + 1):
            for c in range(min_c, max_c + 1):
                cx, cy = self.cell_to_world_center(r, c)
                if (cx - x) ** 2 + (cy - y) ** 2 <= radius_sq:
                    self.set_cell(r, c, value)

    def mark_polygon(self, polygon: list[tuple[float, float]], value: int = OCCUPIED) -> None:
        from .boustrophedon import point_in_polygon

        for r in range(self.rows):
            for c in range(self.cols):
                x, y = self.cell_to_world_center(r, c)
                if point_in_polygon(x, y, polygon):
                    self.set_cell(r, c, value)

    def line_is_clear(self, start: tuple[float, float], end: tuple[float, float], blocked_values: tuple[int, ...] = (OCCUPIED,)) -> bool:
        start_cell = self.world_to_cell(*start)
        end_cell = self.world_to_cell(*end)
        if start_cell is None or end_cell is None:
            return False
        for c, r in self._bresenham(start_cell[1], start_cell[0], end_cell[1], end_cell[0]):
            if self.cells[r][c] in blocked_values:
                return False
        return True

    def _bresenham(self, x0: int, y0: int, x1: int, y1: int) -> list[tuple[int, int]]:
        points: list[tuple[int, int]] = []
        dx = abs(x1 - x0)
        dy = -abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx + dy
        x, y = x0, y0
        while True:
            points.append((x, y))
            if x == x1 and y == y1:
                break
            e2 = 2 * err
            if e2 >= dy:
                err += dy
                x += sx
            if e2 <= dx:
                err += dx
                y += sy
        return points

    def draw(self, surface: pygame.Surface, offset: tuple[int, int] = (0, 0)) -> None:
        ox, oy = offset
        for r in range(self.rows):
            for c in range(self.cols):
                val = self.cells[r][c]
                if val == UNKNOWN:
                    color = CONFIG.unknown
                elif val == FREE:
                    color = CONFIG.free
                else:
                    color = CONFIG.occupied
                rect = pygame.Rect(ox + c * self.cell_size, oy + r * self.cell_size, self.cell_size, self.cell_size)
                pygame.draw.rect(surface, color, rect)
        pygame.draw.rect(surface, (40, 40, 40), pygame.Rect(ox, oy, self.width_px, self.height_px), 2)

    def draw_path(self, surface: pygame.Surface, path: list[tuple[float, float]], color: tuple[int, int, int], offset: tuple[int, int] = (0, 0), width: int = 3) -> None:
        if len(path) < 2:
            return
        ox, oy = offset
        pts = [(int(x + ox), int(y + oy)) for x, y in path]
        pygame.draw.lines(surface, color, False, pts, width)
        for pt in pts[:: max(1, len(pts) // 40)]:
            pygame.draw.circle(surface, color, pt, max(2, width))

    def to_json_dict(self) -> dict:
        return {
            "width_px": self.width_px,
            "height_px": self.height_px,
            "cell_size": self.cell_size,
            "rows": self.rows,
            "cols": self.cols,
            "cells": self.cells,
        }

    def save(self, path: str | Path) -> Path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", encoding="utf-8") as f:
            json.dump(self.to_json_dict(), f, indent=2)
        return path

    @classmethod
    def load(cls, path: str | Path) -> "OccupancyGridMap":
        path = Path(path)
        with path.open("r", encoding="utf-8") as f:
            data = json.load(f)
        obj = cls(data["width_px"], data["height_px"], data["cell_size"])
        obj.cells = data["cells"]
        return obj

    def inflated(self, radius_cells: int = 2):
        clone = OccupancyGridMap(self.width_px, self.height_px, self.cell_size)
        clone.cells = [row[:] for row in self.cells]
        occupied=[]
        for r in range(self.rows):
            for c in range(self.cols):
                if self.cells[r][c] == OCCUPIED:
                    occupied.append((r,c))
        for r,c in occupied:
            for rr in range(max(0,r-radius_cells), min(self.rows,radius_cells+r+1)):
                for cc in range(max(0,c-radius_cells), min(self.cols,radius_cells+c+1)):
                    clone.cells[rr][cc]=OCCUPIED
        return clone
