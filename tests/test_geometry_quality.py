import math
import struct
import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

from robo_sim.platform.catalog import Catalog
from robo_sim.platform.preview import render_arena_svg
from robo_sim.platform.scene import ArenaScene
from robo_sim.simulators.urdf_to_mjcf import make_world, mesh_assets_from_urdf


ROOT = Path(__file__).resolve().parents[1]


class GeometryQualityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = Catalog(ROOT / 'catalog')

    def model(self, robot):
        profile = self.catalog.get('robots', robot)
        return profile, ROOT / profile['urdf'], ET.parse(ROOT / profile['urdf']).getroot()

    def test_bullet_keeps_mujoco_colors_on_separate_visual_links(self):
        from robo_sim.simulators.pybullet_urdf import split_materials

        for name in ("boba", "buba"):
            _, path, robot = self.model(name)
            scene = ET.fromstring(make_world(path))
            expected = {}
            for link in robot.findall("link"):
                for i, visual in enumerate(link.findall("visual")):
                    geom = scene.find(f".//geom[@name='{link.get('name')}_visual_{i}']")
                    expected[visual.get("name")] = tuple(map(float, geom.get("rgba").split()))
            split_materials(robot)
            actual = {}
            for link in robot.findall("link"):
                colors = set()
                for visual in link.findall("visual"):
                    color = tuple(map(float, visual.find("material/color").get("rgba").split()))
                    colors.add(color)
                    actual[visual.get("name")] = color
                self.assertLessEqual(len(colors), 1)
                if "_material_" in link.get("name"):
                    self.assertIsNone(link.find("collision"))
                    self.assertEqual(float(link.find("inertial/mass").get("value")), 0)
            self.assertEqual(actual, expected)

    def test_buba_uses_supplied_official_mechanical_models(self):
        _, path, robot = self.model('buba')
        visuals = {item.get('name'): item for item in robot.findall('.//visual')}
        self.assertEqual(visuals['official_chassis'].find('geometry/mesh').get('filename'), '../meshes/buba/chassis.stl')
        self.assertEqual(visuals['grip_official'].find('geometry/mesh').get('filename'), '../meshes/buba/grip.stl')
        for item in visuals.values():
            mesh = item.find('geometry/mesh')
            if mesh is not None:
                self.assertTrue((path.parent / mesh.get('filename')).is_file())
        self.assertEqual(len(mesh_assets_from_urdf(path)), 5)

    def test_official_chassis_is_210_mm_square(self):
        _, path, robot = self.model('buba')
        filename = robot.find("./link[@name='base_link']/visual[@name='official_chassis']/geometry/mesh").get('filename')
        raw = (path.parent / filename).read_bytes()
        faces = struct.unpack_from('<I', raw, 80)[0]
        self.assertEqual(len(raw), 84 + 50 * faces)
        import numpy as np
        triangles = np.ndarray((faces,), dtype=[('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')], buffer=raw, offset=84)
        vertices = triangles['vertices'].reshape(-1, 3)
        sizes = vertices.max(axis=0) - vertices.min(axis=0)
        self.assertAlmostEqual(sizes[0], .2104, delta=.001)
        self.assertAlmostEqual(sizes[1], .210, delta=.001)
        self.assertLess(sizes[2], .030)

    def test_collision_is_independent_of_mesh_visualization(self):
        for name in ('buba', 'boba'):
            _, _, robot = self.model(name)
            for collision in robot.findall('.//collision'):
                self.assertIsNone(collision.find('geometry/mesh'))
            for link in robot.findall('link'):
                self.assertIsNotNone(link.find('inertial/mass'))
                self.assertTrue(link.findall('collision'))

    def test_boba_has_no_decorative_boards_or_buttons(self):
        _, _, robot = self.model('boba')
        visuals = {item.get('name') for item in robot.findall('.//visual')}
        for removed in ('controller_board', 'motor_shield', 'emergency_button', 'battery_box',
                        'battery_strap', 'wire', 'chips'):
            self.assertNotIn(removed, visuals)
        for structural in ('lower_chassis', 'upper_chassis', 'lift_drive_housing', 'mast_top_crossbeam',
                           'fork_tine_1', 'fork_tine_-1', 'front_support_post', 'rear_support_post'):
            self.assertIn(structural, visuals)

    def test_supports_and_wheels_have_consistent_ground_contact(self):
        for name in ('buba', 'boba'):
            profile, _, robot = self.model(name)
            joints = {joint.get('name'): joint for joint in robot.findall('joint')}
            for wheel_name in ('left_wheel_joint', 'right_wheel_joint'):
                z = float(joints[wheel_name].find('origin').get('xyz').split()[2])
                radius = profile['actions']['drive']['wheel_radius_m']
                self.assertAlmostEqual(profile['start_height_m'] + z - radius, 0, places=5)
            supports = ('support_front_left_joint', 'support_front_right_joint', 'support_rear_joint') if name == 'buba' else ('front_support_joint', 'rear_support_joint')
            for support in supports:
                z = float(joints[support].find('origin').get('xyz').split()[2])
                radius = .010 if name == 'buba' else .013
                self.assertAlmostEqual(profile['start_height_m'] + z - radius, 0, places=5)

    def test_robot_wheel_track_matches_joint_locations(self):
        for name in ('buba', 'boba'):
            profile, _, robot = self.model(name)
            joints = {joint.get('name'): joint for joint in robot.findall('joint')}
            left = float(joints['left_wheel_joint'].find('origin').get('xyz').split()[1])
            right = float(joints['right_wheel_joint'].find('origin').get('xyz').split()[1])
            self.assertAlmostEqual(left - right, profile['actions']['drive']['wheel_track_m'])

    def test_boba_carriage_and_supports_have_visible_connections(self):
        _, _, robot = self.model('boba')
        base = robot.find("./link[@name='base_link']")
        carriage = robot.find("./link[@name='lift_carriage']")

        def bounds(link, visual_name):
            visual = link.find(f"./visual[@name='{visual_name}']")
            center = [float(number) for number in visual.find('origin').get('xyz').split()]
            box = visual.find('geometry/box')
            size = [float(number) for number in box.get('size').split()]
            return [(number - extent / 2, number + extent / 2) for number, extent in zip(center, size)]

        def overlapping(first, second, axis):
            return min(first[axis][1], second[axis][1]) >= max(first[axis][0], second[axis][0])

        rail = bounds(base, 'mast_guide_1')
        slide = bounds(carriage, 'carriage_slide_1')
        offset = .148
        slide[0] = (slide[0][0] + offset, slide[0][1] + offset)
        self.assertTrue(overlapping(rail, slide, 0))

        crossbar = bounds(carriage, 'carriage_fork_mount')
        heel = bounds(carriage, 'fork_heel_1')
        self.assertTrue(overlapping(crossbar, heel, 0))
        self.assertTrue(overlapping(crossbar, heel, 1))

        for support_name in ('front_support', 'rear_support'):
            part = robot.find(f"./link[@name='{support_name}']")
            post = part.find(f"./visual[@name='{support_name}_post']")
            cup = part.find(f"./visual[@name='{support_name}_cup']")
            post_center = float(post.find('origin').get('xyz').split()[2])
            post_length = float(post.find('geometry/cylinder').get('length'))
            cup_center = float(cup.find('origin').get('xyz').split()[2])
            cup_length = float(cup.find('geometry/cylinder').get('length'))
            self.assertLessEqual(post_center - post_length / 2 - (cup_center + cup_length / 2), .0005)

    def test_mjcf_has_mesh_assets_and_disabled_visual_contacts(self):
        for name in ('buba', 'boba'):
            profile, path, _ = self.model(name)
            mjcf = ET.fromstring(make_world(path, initial_height=profile['start_height_m']))
            for geom in mjcf.findall('.//geom'):
                if geom.get('group') == '1':
                    self.assertEqual(geom.get('contype'), '0')
                    self.assertEqual(geom.get('conaffinity'), '0')
            if name == 'buba':
                self.assertEqual(len(mjcf.findall('./asset/mesh')), 5)
                self.assertGreaterEqual(len(mjcf.findall('.//geom[@type="mesh"]')), 5)

    def test_scene_preview_contains_all_essential_markers(self):
        for task_name in ('return_after_70',):
            task = self.catalog.get('tasks', task_name)
            arena = ArenaScene(self.catalog.get('arenas', task['arena']))
            picture = render_arena_svg(arena, task)
            ET.fromstring(picture)
            for zone in arena.zones.values():
                self.assertIn('СТАРТ' if zone['id'].startswith('start') else 'ФИНИШ', picture)
            for line in arena.lines.values():
                self.assertIn(line['label'], picture)

    def test_mujoco_compiles_official_meshes_when_installed(self):
        try:
            import mujoco
        except ImportError:
            self.skipTest('MuJoCo is not installed in this environment')
        path = self.model('buba')[1]
        model = mujoco.MjModel.from_xml_string(make_world(path, .052), assets=mesh_assets_from_urdf(path))
        self.assertEqual(model.nu, 3)
        self.assertEqual(model.nv, 9)

    def test_pybullet_loads_official_meshes_when_installed(self):
        try:
            import pybullet as p
        except ImportError:
            self.skipTest('PyBullet is not installed in this environment')
        connection = p.connect(p.DIRECT)
        try:
            robot = p.loadURDF(str(self.model('buba')[1]), [0, 0, .052], useFixedBase=False,
                               flags=p.URDF_USE_INERTIA_FROM_FILE)
            self.assertGreaterEqual(robot, 0)
            self.assertEqual(p.getNumJoints(robot), 6)
        finally:
            p.disconnect()
