import unittest,math
import numpy as np
from geometric_global_planner import Grid,astar,rrtstar,prune_and_resample,build_grid
from unittest.mock import patch
from geometric_rollout_planner import MotionConfig,motion_step,rollout,plan_rollout,wrap,execution_observed
from local_path_planner import PlannerConfig

class GeometricPlanningTests(unittest.TestCase):
    def test_altitude_clipping_never_moves_mesh_outside_its_bounds(self):
        triangles=np.array([[[20,20,16],[22,20,16],[22,20,62]]],float)
        mesh=dict(triangles=triangles,lo=triangles.min(axis=1),hi=triangles.max(axis=1),
                  bounds_lo=triangles.min(axis=(0,1)),bounds_hi=triangles.max(axis=(0,1)))
        with patch('geometric_global_planner.load_obstacles',return_value=[]),patch('geometric_global_planner.load_meshes',return_value=([mesh],[],1,{})):
            g,_=build_grid('unused',(0,0),(50,50),padding=1)
        self.assertFalse(g.free((22,20)))
        self.assertTrue(g.free((30,28)))

    def test_astar_detours_and_changes_with_goal(self):
        blocked=np.zeros((25,25),bool);blocked[:19,12]=True
        g=Grid(blocked,(0.,0.),1.)
        path,status=astar(g,(2,2),(22,2));self.assertEqual(status['status'],'OK')
        self.assertGreater(path[:,1].max(),18)
        self.assertTrue(all(g.segment_free(a,b) for a,b in zip(path[:-1],path[1:])))
        other,_=astar(g,(2,2),(2,22));self.assertLess(np.linalg.norm(np.diff(other,axis=0),axis=1).sum(),30)

    def test_no_corner_cut_and_no_blocked_fallback(self):
        g=Grid(np.array([[False,True],[True,False]]),(0.,0.),1.)
        self.assertIsNone(astar(g,(0,0),(1,1))[0]);self.assertIsNone(astar(g,(1,0),(1,1))[0])

    def test_pruning_never_cuts_obstacle(self):
        blocked=np.zeros((25,25),bool);blocked[:19,12]=True;g=Grid(blocked,(0.,0.),1.)
        p,_=astar(g,(2,2),(22,2));p=prune_and_resample(p,g,3)
        self.assertTrue(all(g.segment_free(a,b) for a,b in zip(p[:-1],p[1:])))

    def test_rrtstar_seed_and_segments(self):
        g=Grid(np.zeros((25,25),bool),(0.,0.),1.)
        p,s=rrtstar(g,(2,2),(22,22),iterations=100)
        q,_=rrtstar(g,(2,2),(22,22),iterations=100)
        np.testing.assert_allclose(p,q);self.assertEqual(s['status'],'OK')

    def test_yaw_speed_and_rate_continuity(self):
        m=MotionConfig();states,_,_=rollout((0,0,math.radians(179),0,0),8,(60,60),m)
        yaw_steps=[abs(wrap(b-a)) for a,b in zip(states[:-1,2],states[1:,2])]
        self.assertLessEqual(max(yaw_steps),m.max_yaw_rate*m.sample_sec+1e-8)
        self.assertLessEqual(np.abs(np.diff(states[:,4])).max(),m.yaw_rate_change*m.sample_sec+1e-8)
        self.assertLessEqual(np.abs(np.diff(states[:,3])).max(),m.speed_change*m.sample_sec+1e-8)

    def test_actual_command_matches_first_predicted_sample(self):
        cfg=PlannerConfig();initial=(0,0,0,3,.1)
        p=plan_rollout(np.full((48,64),80.),(15,5),cfg,initial=initial)
        self.assertEqual(p.status,'OK')
        expected=motion_step(initial,*p.selected.command,1/30)
        np.testing.assert_allclose(expected,p.selected.motion_states[1])
        self.assertEqual(len(p.selected.points_xy),3)

    def test_horizon_is_time_segments_and_idle_is_not_optimal(self):
        for h in (1,2,3):
            p=plan_rollout(np.full((48,64),80.),(20,0),PlannerConfig(horizon=h))
            self.assertEqual(len(p.selected.motion_states),15*h+1)
            self.assertEqual(len(p.candidates),4*5**h)
            self.assertGreater(p.selected.command[0],0)

    def test_sensor_loss_never_selects_motion(self):
        for value in (np.nan,0.,np.inf,-np.inf):
            self.assertEqual(plan_rollout(np.full((48,64),value),(20,0),PlannerConfig()).status,'NO_SENSOR')

    def test_h1_goal_behind_turns_and_arrives_instead_of_straight_escape(self):
        state=np.zeros(5);goal=np.array([-20.,0.]);depth=np.full((48,64),80.)
        for _ in range(240):
            delta=goal-state[:2];yaw=state[2]
            local=(math.cos(yaw)*delta[0]+math.sin(yaw)*delta[1],
                   -math.sin(yaw)*delta[0]+math.cos(yaw)*delta[1])
            result=plan_rollout(depth,local,PlannerConfig(horizon=1),initial=(0,0,0,state[3],state[4]))
            self.assertEqual(result.status,'OK')
            for _ in range(8):state=motion_step(state,*result.selected.command,1/30)
            if np.linalg.norm(goal-state[:2])<3:break
        self.assertLess(np.linalg.norm(goal-state[:2]),3)

    def test_safe_progress_is_not_hidden_by_a_cheaper_idle_candidate(self):
        from eval.validate_planner_parameters import radial_depth
        result=plan_rollout(radial_depth([(5.51,1.2,3.,3.)]),(3.79,-1.566),PlannerConfig())
        self.assertEqual(result.status,'OK')
        self.assertNotEqual(result.selected.command,(0.,0.))
        self.assertTrue(result.selected.goal_progress_m>0.001 or result.selected.command[1]!=0)

    def test_runtime_guard_uses_same_world_frame_and_rejects_unknown(self):
        from local_path_planner import LocalCostmap,FREE,UNKNOWN
        g=np.full((20,20),FREE,dtype=np.int8)
        cost=LocalCostmap(g,.5,-5.,10.)
        self.assertTrue(execution_observed(cost,[(10,11),(10,12)],(10,10,math.pi/2)))
        g[:]=UNKNOWN
        self.assertFalse(execution_observed(cost,[(10,11),(10,12)],(10,10,math.pi/2)))

    def test_stationary_rollout_with_real_obstacles_has_no_empty_reduction(self):
        from eval.validate_planner_parameters import radial_depth
        p=plan_rollout(radial_depth([(6.,0.,3.,3.)]),(20,0),PlannerConfig())
        self.assertIn(p.status,('OK','NO_PATH'))

if __name__=='__main__':unittest.main()
