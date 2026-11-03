"""Landing height from the shared Gazebo drone's downward depth camera."""
import math
import numpy as np

# Sensor pose z=-0.12m. Lowest visible drone foot is z=-0.20m.
# Existing 0.30m origin-to-surface spacing preserves 0.10m foot clearance.
DOWN_CAMERA_Z_M = -0.12
LANDING_ORIGIN_CLEARANCE_M = 0.30


def pose_at_depth_time(history, stamp, max_difference_sec=.05):
    if not history or stamp is None:
        return None
    t, pose = min(history, key=lambda sample: abs(sample[0]-stamp))
    return pose if abs(t-stamp)<=max_difference_sec else None


def landing_origin_z(depth, pixel_u, pixel_v, odom_z, rgb_width=640, rgb_height=480,clearance=LANDING_ORIGIN_CLEARANCE_M):
    if depth is None or np.asarray(depth).ndim != 2 or not math.isfinite(odom_z):
        return None
    h, w = depth.shape
    u = int(round(pixel_u / rgb_width * w))
    v = int(round(pixel_v / rgb_height * h))
    u, v = min(w-1,max(0,u)), min(h-1,max(0,v))
    patch = np.asarray(depth[max(0,v-2):min(h,v+3),max(0,u-2):min(w,u+3)])
    valid = patch[np.isfinite(patch) & (patch>=.1) & (patch<=400)]
    if len(valid)<5:
        return None
    surface_z = float(odom_z) + DOWN_CAMERA_Z_M - float(np.median(valid))
    return surface_z + clearance
