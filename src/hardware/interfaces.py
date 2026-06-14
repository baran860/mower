"""Hardware abstraction layer prepared for future real-device integration.

The simulator only uses these interfaces indirectly. The intent is to keep the
public contract stable when the hardware backend changes from simulation to real
peripherals (Lidar X4Pro, GPS RTK LC29H, BTS7960, encoders, bumpers, rain sensor).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable


@dataclass(slots=True)
class Pose2D:
    x: float
    y: float
    theta: float = 0.0


@runtime_checkable
class MotorDriver(Protocol):
    def set_velocity(self, linear: float, angular: float) -> None: ...

    def stop(self) -> None: ...


@runtime_checkable
class LidarDevice(Protocol):
    def scan(self) -> list[tuple[float, float, float, bool]]: ...


@runtime_checkable
class GPSSensor(Protocol):
    def read_pose(self) -> Pose2D: ...


@runtime_checkable
class EncoderReader(Protocol):
    def read_ticks(self) -> tuple[float, float]: ...

    def reset(self) -> None: ...


@runtime_checkable
class BumperArray(Protocol):
    def is_triggered(self) -> bool: ...


@runtime_checkable
class RainSensor(Protocol):
    def is_raining(self) -> bool: ...


@runtime_checkable
class BatteryMonitor(Protocol):
    def read_level(self) -> float: ...


@dataclass(slots=True)
class HardwareBundle:
    motor: MotorDriver | None = None
    lidar: LidarDevice | None = None
    gps: GPSSensor | None = None
    encoders: EncoderReader | None = None
    bumpers: BumperArray | None = None
    rain: RainSensor | None = None
    battery: BatteryMonitor | None = None
