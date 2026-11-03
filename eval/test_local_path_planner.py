"""Depth-only 지역 경로 계획 코어의 결정적 단위 시험."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from local_path_planner import (  # noqa: E402
    PlannerConfig, local_to_world, plan_local_path, world_to_local,
)


def scene(default=80.0):
    return np.full((240, 320), default, dtype=np.float32)


class LocalPathPlannerTest(unittest.TestCase):
    def config(self, **kwargs):
        base = dict(horizon=2, max_range_m=24.0, step_length_m=4.0,
                    steering_deg=(-40.0, -20.0, 0.0, 20.0, 40.0))
        base.update(kwargs)
        return PlannerConfig(**base)

    def test_clear_scene_selects_straight_path(self):
        result = plan_local_path(scene(), (30.0, 0.0), self.config())
        self.assertEqual(result.status, "OK")
        self.assertEqual(result.selected.steering_deg, (0.0, 0.0))
        self.assertAlmostEqual(float(result.selected.points_xy[-1, 1]), 0.0, places=5)

    def test_clear_scene_turns_back_toward_goal_after_detour(self):
        result = plan_local_path(scene(), (0.0, -100.0), self.config(horizon=2))
        self.assertEqual(result.status, "OK")
        self.assertLess(result.selected.steering_deg[0], 0.0)
        self.assertGreater(result.selected.goal_progress_m, 0.0)

    def test_center_obstacle_selects_a_detour(self):
        depth = scene()
        depth[60:180, 130:190] = 6.0
        result = plan_local_path(depth, (30.0, 0.0), self.config())
        self.assertEqual(result.status, "OK")
        self.assertFalse(result.selected.collision)
        self.assertNotEqual(result.selected.steering_deg[0], 0.0)
        self.assertGreater(abs(float(result.selected.points_xy[1, 1])), 0.5)

    def test_remembered_side_obstacle_remains_in_costmap(self):
        remembered = np.array([[4.0, 0.0]], dtype=np.float32)
        result = plan_local_path(scene(), (30.0, 0.0), self.config(), remembered)
        self.assertEqual(result.status, "OK")
        self.assertNotEqual(result.selected.steering_deg[0], 0.0)
        self.assertEqual(len(result.costmap.observed_obstacles_xy), 0)
        self.assertEqual(len(result.costmap.raw_obstacles_xy), 1)

    def test_close_wall_returns_no_path(self):
        depth = np.full((240, 320), 1.0, dtype=np.float32)
        result = plan_local_path(depth, (30.0, 0.0), self.config())
        self.assertEqual(result.status, "NO_PATH")
        self.assertIsNone(result.selected)

    def test_horizon_candidate_sets_are_bounded(self):
        for horizon in (1, 2, 3):
            with self.subTest(horizon=horizon):
                result = plan_local_path(scene(), (30.0, 0.0), self.config(horizon=horizon))
                self.assertEqual(result.status, "OK")
                self.assertLessEqual(len(result.candidates), 5 ** horizon)
                self.assertGreater(len(result.candidates), 0)

    def test_world_local_coordinate_round_trip(self):
        origin = (10.0, -3.0)
        yaw = math.radians(37.0)
        world = (18.0, 4.0)
        local = world_to_local(world, origin, yaw)
        restored = local_to_world(local[None, :], origin, yaw)[0]
        np.testing.assert_allclose(restored, world, atol=1e-5)

    def test_invalid_depth_stops(self):
        result = plan_local_path(np.zeros((2, 2), np.float32), (10.0, 0.0), self.config())
        self.assertEqual(result.status, "NO_SENSOR")

    def test_full_size_sensor_failure_inputs_stop(self):
        for value in (np.nan,0.,np.inf,-np.inf):
            with self.subTest(value=value):
                result=plan_local_path(scene(value),(30.,0.),self.config())
                self.assertEqual(result.status,'NO_SENSOR')
                self.assertIsNone(result.selected)

    def test_partial_missing_obstacle_stops_instead_of_free_ray(self):
        depth=scene();depth[:,130:190]=np.nan
        result=plan_local_path(depth,(30.,0.),self.config())
        self.assertEqual(result.status,'NO_SENSOR')
        self.assertIsNone(result.selected)

    def test_unknown_only_columns_not_free(self):
        depth=scene();depth[:,130:190]=np.inf
        result=plan_local_path(depth,(30.,0.),self.config())
        if result.selected is not None:
            self.assertEqual(result.selected.unknown_cost,0)
            self.assertNotEqual(result.selected.steering_deg[0],0)

    def test_few_close_returns_not_hidden_by_far_background(self):
        depth=scene();depth[100:102,130:190]=6.
        result=plan_local_path(depth,(30.,0.),self.config())
        self.assertGreater(len(result.costmap.observed_obstacles_xy),0)
        if result.selected is not None:self.assertNotEqual(result.selected.steering_deg[0],0)


if __name__ == "__main__":
    unittest.main()
