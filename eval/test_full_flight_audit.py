import tempfile
import unittest
from pathlib import Path
from eval.audit_full_flight import audit


WORLD = '''<sdf version="1.6"><world name="test"><model name="low_wall">
<pose>0 0 1 0 0 0</pose><link name="body"><collision name="c">
<geometry><box><size>2 2 2</size></box></geometry></collision></link>
</model></world></sdf>'''


class FullFlightAuditTest(unittest.TestCase):
    def test_final_single_point_is_audited_and_empty_is_not_a_pass(self):
        with tempfile.TemporaryDirectory() as d:
            world=Path(d)/'world.sdf'
            world.write_text(WORLD)
            result=audit([[0,0,0,1]],world)
            self.assertEqual(result['sample_count'],1)
            self.assertFalse(result['collision_free'])
            self.assertFalse(audit([],world)['collision_free'])

    def test_descent_hits_obstacle_but_overflight_does_not(self):
        with tempfile.TemporaryDirectory() as d:
            world = Path(d)/'world.sdf'
            world.write_text(WORLD)
            self.assertTrue(audit([[0,-3,0,5],[1,3,0,5]], world)['collision_free'])
            self.assertFalse(audit([[0,0,0,5],[1,0,0,1]], world)['collision_free'])

