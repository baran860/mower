"""Central configuration for the mower simulator."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class AppConfig:
    window_width: int = 1400
    window_height: int = 820
    panel_width: int = 700
    panel_height: int = 660
    hud_height: int = 100
    fps: int = 60
    title: str = "Autonomous Mower Simulator - Stage 2"

    # World size in pixels for the master map.
    world_width: int = 700
    world_height: int = 760

    # Occupancy grid resolution in world pixels per cell.
    grid_cell_size: int = 10

    robot_radius: int = 14
    robot_max_speed: float = 120.0  # pixels / second
    robot_turn_speed: float = 2.4  # rad / second
    encoder_ticks_per_pixel: float = 4.0

    lidar_range: int = 280
    lidar_rays: int = 360
    lidar_step: int = 3

    free_threshold: float = 0.35
    occ_threshold: float = 0.65

    background: tuple[int, int, int] = (32, 32, 36)
    panel_bg: tuple[int, int, int] = (44, 44, 48)
    text: tuple[int, int, int] = (235, 235, 235)
    unknown: tuple[int, int, int] = (128, 128, 128)
    free: tuple[int, int, int] = (70, 170, 90)
    occupied: tuple[int, int, int] = (210, 60, 60)
    docking: tuple[int, int, int] = (80, 140, 250)
    path: tuple[int, int, int] = (40, 120, 255)
    robot: tuple[int, int, int] = (255, 210, 60)
    ray: tuple[int, int, int] = (255, 240, 160)
    executed: tuple[int, int, int] = (85, 220, 120)
    target: tuple[int, int, int] = (255, 220, 80)
    area: tuple[int, int, int] = (255, 255, 255)


CONFIG = AppConfig()
