"""Temporary goals from front-depth occupancy, independent of scene metadata."""
import numpy as np
from local_path_planner import FREE, OCCUPIED


def bypass_targets(costmap, route_local):
    route = np.asarray(route_local, dtype=float)
    if len(route) < 2:
        return None
    for index, (a, b) in enumerate(zip(route[:-1], route[1:])):
        length = np.linalg.norm(b-a)
        if length < .1:
            continue
        samples = np.linspace(a, b, max(2, int(length/.25)+1))
        hits = samples[(costmap.states_at(samples)==OCCUPIED) &
                       (np.linalg.norm(samples,axis=1)<16)]
        if not len(hits):
            continue
        forward = (b-a)/length
        lateral = np.array([-forward[1], forward[0]])
        hit = hits[0]
        # First acquire a visible side point before the blocking cells.
        for width in (4., 5., 6., 7.):
            for side in (-1, 1):
                offset = side*width*lateral
                entry = hit-2.5*forward+offset
                if costmap.states_at(np.array([entry]))[0]!=FREE:
                    continue
                approach = np.linspace(route[0],entry,20)[2:]
                if np.any(costmap.states_at(approach)!=FREE):
                    continue
                # Keep the side offset until well past the observed obstacle.
                for rejoin in range(index+1,len(route)):
                    if np.dot(route[rejoin]-hit,forward)<8.:
                        continue
                    exit_point = route[rejoin]+offset
                    if costmap.states_at(np.array([exit_point]))[0]==OCCUPIED:
                        continue
                    return [entry,exit_point],rejoin
        return None
    return None
