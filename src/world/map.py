"""Master map - the simulated real world seen by the robot only through sensors."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable

import pygame

from ..config import CONFIG
from .obstacles import CircleObstacle, Obstacle, PolygonObstacle, RectObstacle


@dataclass
class WorldMap:
    width: int = CONFIG.world_width
    height: int = CONFIG.world_height
    obstacles: list[Obstacle] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.obstacles:
            self.obstacles = self._build_demo_world()

    def _build_demo_world(self) -> list[Obstacle]:
        w, h = self.width, self.height
        obstacles: list[Obstacle] = []

        obstacles.append(RectObstacle(pygame.Rect(70, 90, 170, 130), (150, 120, 90)))
        obstacles.append(RectObstacle(pygame.Rect(0, 0, w, 15), (90, 90, 90)))
        obstacles.append(RectObstacle(pygame.Rect(0, h - 15, w, 15), (90, 90, 90)))
        obstacles.append(RectObstacle(pygame.Rect(0, 0, 15, h), (90, 90, 90)))
        obstacles.append(RectObstacle(pygame.Rect(w - 15, 0, 15, h), (90, 90, 90)))

        obstacles.append(PolygonObstacle([(290, 100), (370, 80), (430, 140), (395, 210), (305, 180)], (170, 110, 140)))
        obstacles.append(PolygonObstacle([(500, 500), (615, 475), (650, 560), (570, 645), (480, 610)], (170, 110, 140)))

        for cx, cy, r in [(120, 320, 34), (220, 545, 28), (610, 180, 32), (520, 290, 24), (350, 600, 30)]:
            obstacles.append(CircleObstacle((cx, cy), r, (60, 130, 70)))

        obstacles.append(RectObstacle(pygame.Rect(475, 70, 130, 70), (130, 95, 65)))
        obstacles.append(PolygonObstacle([(260, 350), (420, 330), (450, 380), (300, 410)], (105, 105, 105)))

        return obstacles

    def add_dynamic_circle(self, x: float, y: float, radius: float = 20.0, color: tuple[int, int, int] = (80, 110, 70)) -> CircleObstacle:
        obstacle = CircleObstacle((x, y), radius, color)
        self.obstacles.append(obstacle)
        return obstacle

    def draw(self, surface: pygame.Surface) -> None:
        surface.fill((92, 145, 80))
        grid_color = (80, 130, 70)
        step = 50
        for x in range(0, self.width, step):
            pygame.draw.line(surface, grid_color, (x, 0), (x, self.height), 1)
        for y in range(0, self.height, step):
            pygame.draw.line(surface, grid_color, (0, y), (self.width, y), 1)

        for obstacle in self.obstacles:
            obstacle.draw(surface)

        pygame.draw.rect(surface, (40, 60, 40), pygame.Rect(0, 0, self.width, self.height), 2)

    def is_collision_point(self, x: float, y: float) -> bool:
        if x < 0 or y < 0 or x >= self.width or y >= self.height:
            return True
        return any(obstacle.contains_point(x, y) for obstacle in self.obstacles)

    def is_collision_circle(self, x: float, y: float, radius: float) -> bool:
        if x - radius < 0 or y - radius < 0 or x + radius >= self.width or y + radius >= self.height:
            return True
        samples = 12
        for i in range(samples):
            ang = i * 2 * math.pi / samples
            sx = x + math.cos(ang) * radius
            sy = y + math.sin(ang) * radius
            if self.is_collision_point(sx, sy):
                return True
        return False

    def raycast(self, origin: tuple[float, float], angle: float, max_range: float, step: float = 3.0) -> tuple[float, float, float, bool]:
        ox, oy = origin
        last_x, last_y = ox, oy
        for dist in range(0, int(max_range) + 1, max(1, int(step))):
            x = ox + math.cos(angle) * dist
            y = oy + math.sin(angle) * dist
            last_x, last_y = x, y
            if self.is_collision_point(x, y):
                return x, y, float(dist), True
        return last_x, last_y, float(max_range), False

    def as_iter(self) -> Iterable[Obstacle]:
        return iter(self.obstacles)
