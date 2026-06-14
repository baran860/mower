"""Persistence helpers for map and state data."""

from __future__ import annotations

from dataclasses import asdict
from datetime import datetime
from pathlib import Path
import json

from ..planning.occupancy_grid import OccupancyGridMap


class DataStore:
    def __init__(self, base_dir: str | Path = "output") -> None:
        self.base_dir = Path(base_dir)
        self.base_dir.mkdir(parents=True, exist_ok=True)

    def timestamped(self, prefix: str, suffix: str = ".json") -> Path:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        return self.base_dir / f"{prefix}_{stamp}{suffix}"

    def save_occupancy_map(self, occupancy_map: OccupancyGridMap) -> Path:
        path = self.timestamped("occupancy_grid")
        occupancy_map.save(path)
        return path

    def save_session(self, payload: dict, filename: str | None = None) -> Path:
        path = self.base_dir / (filename or self.timestamped("session").name)
        with path.open("w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)
        return path
