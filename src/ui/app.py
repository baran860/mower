"""Main pygame application for the autonomous mower simulator."""

from __future__ import annotations

import math
from dataclasses import dataclass

import pygame

from ..config import CONFIG
from ..core.mission_manager import MissionManager
from ..data.storage import DataStore
from ..planning.occupancy_grid import OccupancyGridMap
from ..robot.control import ControlState, InputController
from ..robot.robot import Robot
from ..world.map import WorldMap


@dataclass(slots=True)
class UiMode:
    edit_area: bool = False
    mission_active: bool = False
    placing_obstacles: bool = True


class SimulatorApp:
    def __init__(self) -> None:
        pygame.init()
        pygame.display.set_caption(CONFIG.title)
        self.screen = pygame.display.set_mode((CONFIG.window_width, CONFIG.window_height))
        self.clock = pygame.time.Clock()
        self.font = pygame.font.SysFont("consolas", 18)
        self.small_font = pygame.font.SysFont("consolas", 15)

        self.world = WorldMap()
        self.occupancy = OccupancyGridMap()
        self.robot = Robot(x=300, y=500, theta=0.0)
        self.controller = InputController()
        self.store = DataStore()
        self.mission = MissionManager(self.occupancy)
        self.ui = UiMode(edit_area=False, mission_active=False, placing_obstacles=True)

        self.current_polygon: list[tuple[float, float]] = list(self.mission.area_polygon)
        self.status_message = "LPM: dodaj przeszkodę | E: edycja obszaru | C: start koszenia | SPACE: zapisz mapę"
        self.sim_time = 0.0
        self.last_click_pos: tuple[int, int] | None = None

    def run(self) -> None:
        running = True
        while running:
            dt = self.clock.tick(CONFIG.fps) / 1000.0
            self.sim_time += dt
            running = self.handle_events()
            self.update(dt)
            self.render()
        pygame.quit()

    def handle_events(self) -> bool:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return False
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    return False
                if event.key == pygame.K_SPACE:
                    path = self.store.save_occupancy_map(self.occupancy)
                    self.status_message = f"Mapa zapisana: {path.name}"
                elif event.key == pygame.K_r:
                    self.occupancy = OccupancyGridMap()
                    self.mission.occupancy = self.occupancy
                    self.mission.build_coverage_plan()
                    self.status_message = "Occupancy Grid wyczyszczona."
                elif event.key == pygame.K_e:
                    self.ui.edit_area = not self.ui.edit_area
                    self.ui.placing_obstacles = not self.ui.edit_area
                    if self.ui.edit_area:
                        self.current_polygon = list(self.mission.area_polygon)
                        self.status_message = "Tryb edycji obszaru koszenia: klikaj punkty, ENTER zatwierdza, BACKSPACE cofa."
                    else:
                        self.status_message = "Tryb dodawania przeszkód dynamicznych aktywny."
                elif event.key == pygame.K_RETURN and self.ui.edit_area:
                    if len(self.current_polygon) >= 3:
                        self.mission.set_area_polygon(self.current_polygon)
                        self.mission.build_coverage_plan()
                        self.status_message = f"Obszar zapisany. Stripes: {len(self.mission.coverage_waypoints)} punktów."
                    else:
                        self.status_message = "Potrzebujesz co najmniej 3 punktów do obszaru."
                elif event.key == pygame.K_BACKSPACE and self.ui.edit_area and self.current_polygon:
                    self.current_polygon.pop()
                elif event.key == pygame.K_c:
                    self.mission.build_coverage_plan()
                    self.mission.start_coverage()
                    self.ui.mission_active = True
                    self.status_message = "Start misji koszenia: planowanie boustrophedon + A*."
                elif event.key == pygame.K_m:
                    self.ui.mission_active = not self.ui.mission_active
                    if self.ui.mission_active:
                        self.mission.start_coverage()
                        self.status_message = "Autonomia włączona."
                    else:
                        self.mission.stop()
                        self.status_message = "Autonomia wyłączona."
                elif event.key == pygame.K_q:
                    self.ui.placing_obstacles = not self.ui.placing_obstacles
                    self.status_message = f"Tryb przeszkód: {'ON' if self.ui.placing_obstacles else 'OFF'}."
                elif event.key == pygame.K_h:
                    self.mission.state_machine.set(self.mission.state_machine.state)
                    self.status_message = "Stacja dokująca i powrót będą aktywne w kolejnej iteracji."
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                self.last_click_pos = event.pos
                x, y = event.pos
                if x < CONFIG.panel_width and y < CONFIG.panel_height:
                    if self.ui.edit_area:
                        self.current_polygon.append((float(x), float(y)))
                        self.status_message = f"Dodano punkt obszaru: ({x}, {y})."
                    elif self.ui.placing_obstacles:
                        self.world.add_dynamic_circle(x, y, 20.0)
                        self.occupancy.mark_circle(x, y, 20.0)
                        self.mission.set_dynamic_obstacle((x, y), 20.0)
                        self.status_message = f"Dodano przeszkodę dynamiczną: ({x}, {y})."
        return True

    def update(self, dt: float) -> None:
        if self.ui.mission_active and self.mission.state_machine.is_active():
            control = self.mission.update(dt, self.robot.pose())
        else:
            control = self.controller.read()
            self.mission.executed_path.append((self.robot.x, self.robot.y))
            self.mission.executed_path = self.mission.executed_path[-3000:]

        self.robot.update(dt, control, self.world)
        self.robot.scan_and_map(self.world, self.occupancy)

    def render(self) -> None:
        self.screen.fill(CONFIG.background)

        left = pygame.Rect(0, 0, CONFIG.panel_width, CONFIG.panel_height)
        right = pygame.Rect(CONFIG.panel_width, 0, CONFIG.panel_width, CONFIG.panel_height)
        hud = pygame.Rect(0, CONFIG.panel_height, CONFIG.window_width, CONFIG.hud_height)

        pygame.draw.rect(self.screen, CONFIG.panel_bg, left)
        pygame.draw.rect(self.screen, CONFIG.panel_bg, right)
        pygame.draw.rect(self.screen, (25, 25, 28), hud)

        world_surface = self.screen.subsurface(left)
        map_surface = self.screen.subsurface(right)

        self.world.draw(world_surface)
        self.occupancy.draw(map_surface)

        self.draw_overlays(world_surface, offset=(0, 0), show_rays=True)
        self.draw_overlays(map_surface, offset=(CONFIG.panel_width, 0), show_rays=False)

        self.draw_labels()
        pygame.display.flip()

    def draw_overlays(self, surface: pygame.Surface, offset: tuple[int, int], show_rays: bool) -> None:
        ox, oy = offset
        robot_pos = (int(self.robot.x + ox), int(self.robot.y + oy))

        if self.current_polygon:
            pts = [(int(x + ox), int(y + oy)) for x, y in self.current_polygon]
            if len(pts) > 2:
                pygame.draw.polygon(surface, CONFIG.area, pts, 2)
            else:
                for pt in pts:
                    pygame.draw.circle(surface, CONFIG.area, pt, 4)

        if self.mission.coverage_waypoints:
            self.occupancy.draw_path(surface, self.mission.coverage_waypoints, CONFIG.path, offset=(ox, oy), width=2)
        if self.mission.executed_path:
            self.occupancy.draw_path(surface, self.mission.executed_path, CONFIG.executed, offset=(ox, oy), width=3)
        if self.mission.current_target() is not None:
            tx, ty = self.mission.current_target()
            pygame.draw.circle(surface, CONFIG.target, (int(tx + ox), int(ty + oy)), 8)
            pygame.draw.circle(surface, (20, 20, 20), (int(tx + ox), int(ty + oy)), 8, 2)

        if show_rays and self.robot.last_scan:
            for angle, dist, x, y, hit in self.robot.last_scan[::6]:
                end = (int(x + ox), int(y + oy))
                pygame.draw.line(surface, CONFIG.ray, robot_pos, end, 1)
                if hit:
                    pygame.draw.circle(surface, CONFIG.occupied, end, 2)

        self.robot.draw(surface, CONFIG.robot)

        if not show_rays:
            dock_x, dock_y = 80, CONFIG.panel_height - 80
            pygame.draw.circle(surface, CONFIG.docking, (dock_x, dock_y), 12)
            pygame.draw.circle(surface, (255, 255, 255), (dock_x, dock_y), 12, 2)

    def draw_labels(self) -> None:
        mission_label = self.mission.state_machine.label()
        lines = [
            "Master Map: lewa strona | Occupancy Grid: prawa strona",
            f"Robot: x={self.robot.x:.1f} y={self.robot.y:.1f} theta={math.degrees(self.robot.theta):.1f}° | bateria={self.robot.battery:.1f}%",
            f"Stan: {mission_label} | punkty obszaru: {len(self.current_polygon)} | waypointy: {len(self.mission.coverage_waypoints)} | lokalna ścieżka: {len(self.mission.local_path)}",
            self.status_message,
        ]
        for i, line in enumerate(lines):
            surf = self.font.render(line, True, CONFIG.text)
            self.screen.blit(surf, (12, CONFIG.panel_height + 6 + i * 16))

        hint = self.small_font.render(
            "E = edycja obszaru | ENTER = zatwierdź obszar | C = start koszenia | LPM = dodaj przeszkodę | R = reset mapy | SPACE = zapis",
            True,
            (180, 180, 180),
        )
        self.screen.blit(hint, (12, CONFIG.panel_height + 42))
