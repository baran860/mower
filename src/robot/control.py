"""Keyboard and joystick control helpers."""

from __future__ import annotations

from dataclasses import dataclass

import pygame


@dataclass
class ControlState:
    throttle: float = 0.0
    turn: float = 0.0


class InputController:
    def __init__(self) -> None:
        self.joysticks: list[pygame.joystick.Joystick] = []
        pygame.joystick.init()
        for i in range(pygame.joystick.get_count()):
            js = pygame.joystick.Joystick(i)
            js.init()
            self.joysticks.append(js)

    def read(self) -> ControlState:
        keys = pygame.key.get_pressed()
        throttle = 0.0
        turn = 0.0

        if keys[pygame.K_UP] or keys[pygame.K_w]:
            throttle += 1.0
        if keys[pygame.K_DOWN] or keys[pygame.K_s]:
            throttle -= 1.0
        if keys[pygame.K_LEFT] or keys[pygame.K_a]:
            turn += 1.0
        if keys[pygame.K_RIGHT] or keys[pygame.K_d]:
            turn -= 1.0

        if self.joysticks:
            js = self.joysticks[0]
            axis_turn = js.get_axis(0)
            axis_throttle = -js.get_axis(1)
            deadzone = 0.15
            if abs(axis_throttle) > deadzone:
                throttle = axis_throttle
            if abs(axis_turn) > deadzone:
                turn = axis_turn

        return ControlState(throttle=throttle, turn=turn)
