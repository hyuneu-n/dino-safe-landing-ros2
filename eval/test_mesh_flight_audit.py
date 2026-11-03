import math
import unittest
import tempfile
import numpy as np
from eval.audit_mesh_flight import triangle_xy_distance, mesh_triangles, audit
from pathlib import Path


class MeshAuditTest(unittest.TestCase):
    def test_horizontal_triangle_inside_and_outside(self):
        tri=np.array([[0,0,0],[2,0,0],[0,2,0]],float)
        self.assertEqual(triangle_xy_distance(np.array([.5,.5,.2]),tri),0)
        self.assertAlmostEqual(triangle_xy_distance(np.array([3,0,.2]),tri),1)
        self.assertTrue(math.isinf(triangle_xy_distance(np.array([.5,.5,1]),tri)))

    def test_vertical_wall_and_height_clipping(self):
        tri=np.array([[2,-2,0],[2,2,0],[2,0,4]],float)
        self.assertAlmostEqual(triangle_xy_distance(np.array([1.6,0,2]),tri),.4)
        self.assertTrue(math.isinf(triangle_xy_distance(np.array([1.6,0,5]),tri)))

    def test_existing_city_asset_reads_finite_triangles(self):
        root=Path(__file__).resolve().parents[1]
        triangles=mesh_triangles(root/'worlds/generated/metropolis_seed0_assets/west_ground_ramp.dae')
        self.assertGreater(len(triangles),100)
        self.assertEqual(triangles.shape[1:],(3,3))
        self.assertTrue(np.all(np.isfinite(triangles)))

    def test_complete_mesh_audit_crossing_and_clear_flights(self):
        dae='''<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema">
<asset><unit meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_geometries><geometry id="g"><mesh>
<source id="p"><float_array id="a">2 -2 0 2 2 0 2 0 4</float_array>
<technique_common><accessor source="#a" count="3" stride="3"/></technique_common></source>
<vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
<triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
</mesh></geometry></library_geometries><library_visual_scenes><visual_scene id="s">
<node><instance_geometry url="#g"/></node></visual_scene></library_visual_scenes></COLLADA>'''
        with tempfile.TemporaryDirectory() as d:
            mesh=Path(d)/'wall.dae';mesh.write_text(dae)
            world=Path(d)/'world.sdf'
            world.write_text(f'''<sdf><world name="w"><model name="wall"><link name="l"><collision name="c">
<geometry><mesh><uri>file://{mesh}</uri></mesh></geometry></collision></link></model></world></sdf>''')
            crossing=audit([[0,0,0,1],[1,4,0,1]],world)
            self.assertFalse(crossing['mesh_surface_clear'])
            self.assertGreater(crossing['surface_overlap_samples'],0)
            self.assertTrue(audit([[0,0,0,6],[1,4,0,6]],world)['mesh_surface_clear'])
