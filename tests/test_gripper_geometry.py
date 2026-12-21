import math
import sys
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))

from robo_sim.platform.catalog import Catalog


class GripperGeometryTests(unittest.TestCase):
    def test_spatula_fits_between_stands_and_clears_floor(self):
        import tempfile
        from robo_sim.platform.equipment import attach_equipment

        robot = Catalog().get("robots", "buba")
        with tempfile.TemporaryDirectory() as directory:
            path = attach_equipment(ROOT / robot["urdf"], ROOT / "catalog/equipment/scoop_tray.xml", directory)
            model = ET.parse(path)
        joint = model.find("joint[@name='servo_joint']")
        pivot = list(map(float, joint.find("origin").get("xyz").split()))
        for name in ("motor_shaft", "idler_shaft"):
            origin = model.find(f".//visual[@name='{name}']/origin")
            self.assertEqual(list(map(float, origin.get("xyz").split()))[::2], pivot[::2])
        arm = model.find("link[@name='servo_arm']")
        self.assertEqual({c.get("name") for c in arm.findall("collision")},
                         {"blade", "heel", "lever", "hub", "axle"})
        blade = arm.find("collision[@name='blade']")
        x, y, z = map(float, blade.find("origin").get("xyz").split())
        length, width, height = map(float, blade.find("geometry/box").get("size").split())
        self.assertAlmostEqual(pivot[1] + y, 0)
        self.assertLess(width, .032)
        angle = float(joint.find("limit").get("upper"))
        bottom = (robot["start_height_m"] + pivot[2] + (z - height/2) * math.cos(angle)
                  - (x + length/2) * math.sin(angle))
        self.assertGreater(bottom, .005)

    def test_urdf_scoop_rails_leave_space_for_cube(self):
        urdf = ET.parse(ROOT / 'src/robo_sim/robots/models/buba.urdf').getroot()
        self.assertEqual(urdf.find("./joint[@name='servo_joint']/axis").get('xyz'), '0 1 0')
        link = urdf.find("./link[@name='servo_arm']")
        self.assertIsNone(link.find("./collision[@name='grip_physics']"))
        rails = {node.get('name'): node for node in link.findall('collision')}
        self.assertEqual(set(rails), {'grip_left_rail', 'grip_right_rail', 'grip_front_crossbar'})
        for node in rails.values():
            self.assertEqual(node.find('geometry/box') is not None, True)
        mesh = link.find("./visual[@name='grip_official']/geometry/mesh")
        self.assertTrue((ROOT / 'src/robo_sim/robots/models' / mesh.get('filename')).is_file())
        for name in ('grip_left_rail', 'grip_right_rail'):
            center_y = float(rails[name].find('origin').get('xyz').split()[1])
            half_width = float(rails[name].find('geometry/box').get('size').split()[1]) / 2
            self.assertGreater(abs(center_y + .065) - half_width, .04 / 2)
        crossbar = rails['grip_front_crossbar']
        front_x = float(crossbar.find('origin').get('xyz').split()[0])
        front_width = float(crossbar.find('geometry/box').get('size').split()[0])
        self.assertGreater(front_x - front_width / 2, .065 + .04 / 2)

    def test_mesh_dimensions_and_clearance_over_servo_travel(self):
        import struct
        mesh_path = ROOT / 'src/robo_sim/robots/meshes/buba/grip.stl'
        data = mesh_path.read_bytes()
        faces = struct.unpack_from('<I', data, 80)[0]
        self.assertEqual(len(data), 84 + faces * 50)
        points = [vertex for i in range(faces)
                  for vertex in struct.iter_unpack('<3f', data[96+50*i:132+50*i])]
        for axis, length in enumerate((.120, .136)):
            values = [v[axis] for v in points]
            self.assertAlmostEqual(max(values)-min(values), length, delta=.003)
        robot = ET.parse(ROOT / 'src/robo_sim/robots/models/buba.urdf').getroot()
        origin = robot.find("./joint[@name='servo_joint']/origin")
        pivot_z = .052 + float(origin.get('xyz').split()[2])
        for angle in (Catalog().get('robots', 'buba')['actions']['servo'][key]
                      for key in ('min_rad', 'max_rad')):
            bottom = min(pivot_z + z*math.cos(angle) - x*math.sin(angle)
                         for x, y, z in points)
            self.assertGreater(bottom, 0)



if __name__ == '__main__':
    unittest.main()
