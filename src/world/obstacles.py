"""Obstacle primitives used by the master map."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Iterable

import pygame


class Obstacle(ABC):
    @abstractmethod
    def draw(self, surface: pygame.Surface) -> None:
        raise NotImplementedError

    @abstractmethod
    def contains_point(self, x: float, y: float) -> bool:
        raise NotImplementedError


@dataclass
class RectObstacle(Obstacle):
    rect: pygame.Rect
    color: tuple[int, int, int] = (120, 80, 50)

    def draw(self, surface: pygame.Surface) -> None:
        pygame.draw.rect(surface, self.color, self.rect)

    def contains_point(self, x: float, y: float) -> bool:
        return self.rect.collidepoint(x, y)


@dataclass
class CircleObstacle(Obstacle):
    center: tuple[float, float]
    radius: float
    color: tuple[int, int, int] = (70, 120, 70)

    def draw(self, surface: pygame.Surface) -> None:
        pygame.draw.circle(surface, self.color, (int(self.center[0]), int(self.center[1])), int(self.radius))

    def contains_point(self, x: float, y: float) -> bool:
        dx = x - self.center[0]
        dy = y - self.center[1]
        return dx * dx + dy * dy <= self.radius * self.radius


@dataclass
class PolygonObstacle(Obstacle):
    points: list[tuple[float, float]]
    color: tuple[int, int, int] = (100, 100, 100)

    def draw(self, surface: pygame.Surface) -> None:
        pygame.draw.polygon(surface, self.color, self.points)

    def contains_point(self, x: float, y: float) -> bool:
        # Ray-casting point-in-polygon test.
        inside = False
        n = len(self.points)
        px, py = x, y
        for i in range(n):
            x1, y1 = self.points[i]
            x2, y2 = self.points[(i + 1) % n]
            intersect = ((y1 > py) != (y2 > py)) and (
                px < (x2 - x1) * (py - y1) / ((y2 - y1) + 1e-12) + x1
            )
            if intersect:
                inside = not inside
        return inside


def iter_obstacles(obstacles: Iterable[Obstacle]):
    yield from obstacles
