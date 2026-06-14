"""Robot state machine used by the mission manager."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto


class RobotState(Enum):
    IDLE = auto()
    MAPPING = auto()
    COVERAGE = auto()
    REPLAN = auto()
    RETURN_HOME = auto()
    CHARGING = auto()
    RAIN_RETURN = auto()


@dataclass(slots=True)
class RobotStateMachine:
    state: RobotState = RobotState.IDLE

    def set(self, new_state: RobotState) -> None:
        self.state = new_state

    def is_active(self) -> bool:
        return self.state in {
            RobotState.MAPPING,
            RobotState.COVERAGE,
            RobotState.REPLAN,
            RobotState.RETURN_HOME,
            RobotState.RAIN_RETURN,
        }

    def label(self) -> str:
        return self.state.name
