"""Mission orchestration for coverage planning and local re-planning."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

from ..config import CONFIG
from ..planning.coverage_planner import CoveragePlanner
from ..planning.local_planner import AStarLocalPlanner, LocalPlanResult
from ..planning.occupancy_grid import OCCUPIED, OccupancyGridMap
from .robot_state_machine import RobotState, RobotStateMachine
from ..robot.control import ControlState


@dataclass(slots=True)
class MissionManager:
    occupancy: OccupancyGridMap
    coverage_planner: CoveragePlanner = field(default_factory=CoveragePlanner)
    local_planner: AStarLocalPlanner = field(default_factory=AStarLocalPlanner)
    state_machine: RobotStateMachine = field(default_factory=RobotStateMachine)
    home_pose: tuple[float, float] = (80.0, 80.0)
    dock_pose: tuple[float, float] = (80.0, CONFIG.world_height - 80.0)
    area_polygon: list[tuple[float, float]] = field(default_factory=lambda: [
        (40.0, 40.0),
        (660.0, 40.0),
        (660.0, 700.0),
        (40.0, 700.0),
    ])
    coverage_waypoints: list[tuple[float, float]] = field(default_factory=list)
    coverage_index: int = 0
    local_path: list[tuple[float, float]] = field(default_factory=list)
    local_path_index: int = 0
    executed_path: list[tuple[float, float]] = field(default_factory=list)
    replan_needed: bool = True
    last_plan: LocalPlanResult | None = None
    target_radius: float = 16.0
    path_lead_distance: float = 28.0

    def set_area_polygon(self, polygon: list[tuple[float, float]]) -> None:
        if len(polygon) >= 3:
            self.area_polygon = polygon
            self.replan_needed = True
            self.coverage_index = 0
            self.local_path.clear()
            self.local_path_index = 0

    def build_coverage_plan(self) -> None:
        plan = self.coverage_planner.plan(self.occupancy, self.area_polygon)
        self.coverage_waypoints = plan.waypoints
        self.coverage_index = 0
        self.replan_needed = True
        self.local_path.clear()
        self.local_path_index = 0

    def start_coverage(self) -> None:
        if not self.coverage_waypoints:
            self.build_coverage_plan()
        if self.coverage_waypoints:
            self.state_machine.set(RobotState.COVERAGE)
            self.replan_needed = True

    def stop(self) -> None:
        self.state_machine.set(RobotState.IDLE)
        self.local_path.clear()
        self.local_path_index = 0

    def set_dynamic_obstacle(self, center: tuple[float, float], radius: float) -> None:
        self.occupancy.mark_circle(center[0], center[1], radius, OCCUPIED)
        self.build_coverage_plan()
        self.replan_needed = True
        if self.state_machine.state == RobotState.COVERAGE:
            self.state_machine.set(RobotState.REPLAN)

    def current_target(self) -> tuple[float, float] | None:
        if 0 <= self.coverage_index < len(self.coverage_waypoints):
            return self.coverage_waypoints[self.coverage_index]
        return None

    def _path_blocked(self) -> bool:
        for pt in self.local_path[self.local_path_index : self.local_path_index + 12]:
            cell = self.occupancy.world_to_cell(*pt)
            if cell is None:
                return True
            r, c = cell
            if self.occupancy.cells[r][c] == OCCUPIED:
                return True
        return False

    def _compute_local_path(self, robot_pose: tuple[float, float]) -> None:
        target = self.current_target()
        if target is None:
            self.local_path = []
            self.local_path_index = 0
            return
        plan = self.local_planner.plan(robot_pose, target, self.occupancy, self.area_polygon)
        self.last_plan = plan
        self.local_path = plan.path
        self.local_path_index = 0
        self.replan_needed = False

    def _advance_target_if_reached(self, robot_pose: tuple[float, float]) -> None:
        target = self.current_target()
        if target is None:
            return
        if math.dist(robot_pose, target) <= self.target_radius:
            self.coverage_index += 1
            self.replan_needed = True
            self.local_path.clear()
            self.local_path_index = 0

    def _follow_path(self, robot_pose: tuple[float, float, float]) -> ControlState:
        if not self.local_path or self.local_path_index >= len(self.local_path):
            return ControlState(0.0, 0.0)

        rx, ry, theta = robot_pose
        waypoint = self.local_path[self.local_path_index]
        if math.dist((rx, ry), waypoint) <= self.path_lead_distance:
            self.local_path_index = min(self.local_path_index + 1, len(self.local_path) - 1)
            waypoint = self.local_path[self.local_path_index]

        dx = waypoint[0] - rx
        dy = waypoint[1] - ry
        desired = math.atan2(dy, dx)
        err = (desired - theta + math.pi) % (2 * math.pi) - math.pi

        turn = max(-1.0, min(1.0, err / 0.8))
        speed_scale = max(0.15, 1.0 - min(1.0, abs(err) / 1.2))
        if abs(err) > 1.1:
            throttle = 0.0
        else:
            throttle = 0.65 * speed_scale
        return ControlState(throttle=throttle, turn=turn)

    def update(self, dt: float, robot_pose: tuple[float, float, float], rain: bool = False) -> ControlState:
        if rain and self.state_machine.state in {RobotState.COVERAGE, RobotState.REPLAN}:
            self.state_machine.set(RobotState.RAIN_RETURN)
            self.replan_needed = True

        self.executed_path.append((robot_pose[0], robot_pose[1]))
        self.executed_path = self.executed_path[-3000:]

        if self.state_machine.state == RobotState.IDLE:
            return ControlState(0.0, 0.0)

        if self.state_machine.state == RobotState.COVERAGE:
            self._advance_target_if_reached(robot_pose[:2])
            if self.current_target() is None:
                self.stop()
                return ControlState(0.0, 0.0)
            if self.replan_needed or not self.local_path:
                self._compute_local_path(robot_pose[:2])
            elif self._path_blocked():
                self.state_machine.set(RobotState.REPLAN)
                self.replan_needed = True
            return self._follow_path(robot_pose)

        if self.state_machine.state == RobotState.REPLAN:
            self._compute_local_path(robot_pose[:2])
            self.state_machine.set(RobotState.COVERAGE)
            return self._follow_path(robot_pose)

        if self.state_machine.state in {RobotState.RETURN_HOME, RobotState.RAIN_RETURN}:
            goal = self.dock_pose if self.state_machine.state == RobotState.RAIN_RETURN else self.home_pose
            plan = self.local_planner.plan(robot_pose[:2], goal, self.occupancy, self.area_polygon)
            self.last_plan = plan
            self.local_path = plan.path
            self.local_path_index = 0
            if self.local_path:
                return self._follow_path(robot_pose)
            return ControlState(0.0, 0.0)

        return ControlState(0.0, 0.0)
