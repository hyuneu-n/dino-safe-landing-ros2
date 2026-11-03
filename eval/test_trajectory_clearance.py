import tempfile
from pathlib import Path
import unittest

from eval.trajectory_clearance import DEFAULT_DRONE_RADIUS_M, audit_trajectory, ObstacleIndex, _signed_surface_distance
import numpy as np


WORLD = """<sdf version='1.6'><world name='w'>
<model name='wall'><static>true</static><pose>5 0 2 0 0 0</pose><link name='l'>
<collision name='c'><geometry><box><size>2 2 6</size></box></geometry></collision>
</link></model></world></sdf>"""


class TrajectoryClearanceTest(unittest.TestCase):
    def test_index_matches_brute_force_for_rotated_and_large_shapes(self):
        rng = np.random.default_rng(7)
        obstacles = [dict(name=str(i), kind='box', x=float(rng.uniform(-50,50)),
                          y=float(rng.uniform(-50,50)), sx=float(rng.uniform(1,60)),
                          sy=float(rng.uniform(1,30)), yaw=float(rng.uniform(-3,3))) for i in range(80)]
        obstacles.append(dict(name='cylinder', kind='cylinder', x=3., y=4., radius=5.))
        index = ObstacleIndex(obstacles)
        for point in rng.uniform(-70,70,(100,2)):
            expected = min((_signed_surface_distance(point,o),o['name']) for o in obstacles)
            actual = index.nearest(point)
            self.assertAlmostEqual(actual[0],expected[0],places=8)
            self.assertEqual(actual[1],expected[1])

    def test_default_radius_covers_propeller_envelope(self):
        self.assertGreaterEqual(DEFAULT_DRONE_RADIUS_M, (2 * 0.21 ** 2) ** 0.5 + 0.15)

    def test_detects_collision_and_clear_route(self):
        with tempfile.TemporaryDirectory() as tmp:
            world = Path(tmp) / "test.world"
            world.write_text(WORLD)
            hit = audit_trajectory([(0, 0, 2), (10, 0, 2)], world, flight_z=2)
            clear = audit_trajectory([(0, 3, 2), (10, 3, 2)], world, flight_z=2)
            self.assertFalse(hit["collision_free"])
            self.assertTrue(clear["collision_free"])
            self.assertAlmostEqual(clear["minimum_surface_clearance_m"], 2.0, places=5)


if __name__ == "__main__":
    unittest.main()
