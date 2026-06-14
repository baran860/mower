
from dataclasses import dataclass
from .occupancy_grid import OCCUPIED
@dataclass(slots=True)
class CoveragePlan:
    area_polygon:list
    waypoints:list
    stripes_count:int
class CoveragePlanner:
    def __init__(self,lane_spacing_cells=2): self.lane_spacing_cells=max(1,lane_spacing_cells)
    def plan(self,grid,area_polygon):
        way=[]
        direction=True
        for r in range(0,grid.rows,self.lane_spacing_cells):
            cols=range(grid.cols) if direction else range(grid.cols-1,-1,-1)
            segment=[]
            for c in cols:
                if grid.cells[r][c] != OCCUPIED:
                    segment.append(grid.cell_to_world_center(r,c))
                else:
                    if segment: way.extend(segment); segment=[]
            if segment: way.extend(segment)
            direction=not direction
        return CoveragePlan(area_polygon,way,len(way))
