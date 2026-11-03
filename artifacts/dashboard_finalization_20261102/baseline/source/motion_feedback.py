"""ROS-independent measured-pose gate for kinematic, not force-based control."""
from dataclasses import dataclass
import math


@dataclass
class PoseFeedback:
    pose: tuple | None = None
    stamp: float | None = None
    received: float | None = None
    consumed_stamp: float | None = None
    max_dt: float = 0.1
    timeout: float = 0.8

    def observe(self, stamp, pose, received):
        """Accept only finite, strictly newer simulation-time observations."""
        values = (stamp, received, *pose)
        if len(pose) != 4 or not all(math.isfinite(v) for v in values):
            return False
        if self.stamp is not None and stamp <= self.stamp:
            return False
        self.stamp, self.pose, self.received = stamp, tuple(pose), received
        return True

    def consume(self, now, nominal_dt):
        """Integrate once per new measurement; never catch up a long gap at once."""
        if self.received is None or not 0 <= now - self.received <= self.timeout:
            return None, 'STALE_ODOM'
        if self.consumed_stamp == self.stamp:
            return None, 'WAIT_ODOM'
        dt = nominal_dt if self.consumed_stamp is None else self.stamp - self.consumed_stamp
        self.consumed_stamp = self.stamp
        return min(dt, self.max_dt), 'READY'
