import sys
from pathlib import Path
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root),str(root/'dashboard')]
import numpy as np
from local_path_planner import LocalCostmap
from local_bypass import bypass_targets
from obstacles import points_ahead

def test_bypass_uses_observed_side_space_and_rejoins_downstream():
    grid=np.zeros((81,49),dtype=np.int8)
    grid[36:45,19:26]=100
    costmap=LocalCostmap(grid,.5,-20.,24.)
    route=[(0,0),(8,0),(14,0),(22,0)]
    points,rejoin=bypass_targets(costmap,route)
    assert abs(points[0][1])>=4 and rejoin==3 and points[1][0]==22
    grid[:]=-1
    grid[36:45,19:26]=100
    assert bypass_targets(costmap,route) is None

def test_appearance_point_is_ahead_of_route_projection():
    assert next(points_ahead([(0,0),(30,0),(30,30)],(20,1)))==(30,14)
