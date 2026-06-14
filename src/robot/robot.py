"""Robot model used by the simulator."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

from ..config import CONFIG
from ..world.map import WorldMap
from .control import ControlState
from .sensors import EncoderSensor, GPSSensor, LidarSensor


@dataclass
class Robot:
    x: float
    y: float
    theta: float = 0.0
    radius: int = CONFIG.robot_radius
    max_speed: float = CONFIG.robot_max_speed
    turn_speed: float = CONFIG.robot_turn_speed
    battery: float = 100.0
    gps: GPSSensor = field(default_factory=GPSSensor)
    encoders: EncoderSensor = field(default_factory=EncoderSensor)
    lidar: LidarSensor = field(default_factory=LidarSensor)
    mapping_enabled: bool = True
    last_scan: list[tuple[float, float, float, bool]] = field(default_factory=list)
    covered_distance: float = 0.0

    def pose(self) -> tuple[float, float, float]:
        return self.x, self.y, self.theta

    def update(self, dt: float, control: ControlState, world: WorldMap) -> None:
        linear = control.throttle * self.max_speed
        angular = control.turn * self.turn_speed

        prev_x, prev_y = self.x, self.y
        self.theta = (self.theta + angular * dt) % (2 * math.pi)

        dx = math.cos(self.theta) * linear * dt
        dy = math.sin(self.theta) * linear * dt
        next_x = self.x + dx
        next_y = self.y + dy

        if not world.is_collision_circle(next_x, next_y, self.radius):
            self.x = next_x
            self.y = next_y
        else:
            linear = 0.0

        moved = math.hypot(self.x - prev_x, self.y - prev_y)
        self.covered_distance += moved
        self.encoders.update(moved / 2.0, moved / 2.0)
        self.battery = max(0.0, self.battery - (abs(linear) * 0.0012 + abs(angular) * 0.015) * dt)

    def scan_and_map(self, world: WorldMap, occupancy_map: "OccupancyGridMap") -> None:
        self.last_scan = self.lidar.scan(world, self)
        if not self.mapping_enabled:
            return
        for angle, dist, x, y, hit in self.last_scan:
            occupancy_map.update_ray((self.x, self.y), angle, dist, hit)

    def draw(self, surface, color) -> None:
        import pygame

        pygame.draw.circle(surface, color, (int(self.x), int(self.y)), self.radius)
        heading = (
            self.x + math.cos(self.theta) * self.radius * 1.8,
            self.y + math.sin(self.theta) * self.radius * 1.8,
        )
        pygame.draw.line(surface, (20, 20, 20), (int(self.x), int(self.y)), (int(heading[0]), int(heading[1])), 3)
