"""Sensor abstractions for future integration with real hardware."""

from __future__ import annotations

from dataclasses import dataclass
import math

from ..config import CONFIG
from ..world.map import WorldMap


@dataclass
class GPSSensor:
    """Ideal GPS RTK placeholder for the first simulator stage."""

    def read(self, robot: "Robot") -> tuple[float, float]:
        return robot.x, robot.y


@dataclass
class EncoderSensor:
    left_ticks: float = 0.0
    right_ticks: float = 0.0

    def reset(self) -> None:
        self.left_ticks = 0.0
        self.right_ticks = 0.0

    def update(self, left_distance_px: float, right_distance_px: float) -> None:
        self.left_ticks += left_distance_px * CONFIG.encoder_ticks_per_pixel
        self.right_ticks += right_distance_px * CONFIG.encoder_ticks_per_pixel

    def read(self) -> tuple[float, float]:
        return self.left_ticks, self.right_ticks


@dataclass
class LidarSensor:
    rays: int = CONFIG.lidar_rays
    max_range: int = CONFIG.lidar_range
    step: int = CONFIG.lidar_step

    def scan(self, world: WorldMap, robot: "Robot") -> list[tuple[float, float, float, bool]]:
        origin = (robot.x, robot.y)
        result = []
        for i in range(self.rays):
            angle = robot.theta + i * 2 * math.pi / self.rays
            x, y, dist, hit = world.raycast(origin, angle, self.max_range, self.step)
            result.append((angle, dist, x, y, hit))
        return result
