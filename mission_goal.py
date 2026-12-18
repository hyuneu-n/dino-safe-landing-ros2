"""ROS-independent, asynchronous global goal preparation and safe route anchoring."""
import numpy as np
from geometric_global_planner import build_grid, astar, prune_and_resample


def prepare_goal(world, start, goal, extra=()):
    grid, _ = build_grid(world, start, goal)
    if extra:
        from scenario_navigation import overlay_obstacles
        grid=overlay_obstacles(grid,extra)
    path, status = astar(grid, start, goal)
    if path is None:
        return None, None, status
    return grid, prune_and_resample(path, grid), status


def anchor_route(grid, path, current):
    """Do not apply a delayed route unless a current-pose connector is free."""
    points = np.asarray(path, dtype=float)
    nearest = int(np.argmin(np.linalg.norm(points-np.asarray(current), axis=1)))
    if not grid.segment_free(current, points[nearest]):
        return None
    tail = points[nearest:]
    if np.linalg.norm(tail[0]-current) < .01:
        tail = tail[1:]
    return [tuple(current), *map(tuple, tail)] if len(tail) else None


def prepare_ground_goal(world,start,goal,extra=()):
    from ground_policy import GroundPolicy
    from functools import lru_cache
    policy=_ground_policy(str(world))
    ground=policy.validate(*goal,extra=extra)
    grid,path,status=prepare_goal(world,start,goal,extra=extra)
    return grid,path,dict(status,surface_z_m=ground['z'],ground_only=True)


from functools import lru_cache
@lru_cache(maxsize=2)
def _ground_policy(world):
    from ground_policy import GroundPolicy
    return GroundPolicy.from_world(world)

