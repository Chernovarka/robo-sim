import copy
import math
import subprocess
import sys
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts/robot_demo"))

from robo_sim.platform.catalog import Catalog
from robo_sim.platform.grading import validate_grading
from robo_sim.platform.scene import ArenaScene
from robo_sim.training.sensors import observe, sensor_mounts
from robo_sim.training.world import TrainingWorld


class FakePyBullet:
    GEOM_BOX = 1

    def __init__(self):
        self.bodies = []

    def createCollisionShape(self, shape, halfExtents):
        return len(self.bodies) + 1

    def createVisualShape(self, shape, halfExtents, rgbaColor):
        return len(self.bodies) + 10

    def getQuaternionFromEuler(self, angles):
        return [0, 0, math.sin(angles[2] / 2), math.cos(angles[2] / 2)]

    def createMultiBody(self, **parameters):
        self.bodies.append(parameters)
        return len(self.bodies)


class PlatformSceneTests(unittest.TestCase):
    def setUp(self):
        self.catalog = Catalog(ROOT / "catalog")
        self.robot = self.catalog.get("robots", "boba")
        self.arena_info = self.catalog.get("arenas", "inspection_training")
        self.arena = ArenaScene(self.arena_info)
        self.task = self.catalog.get("tasks", "inspection_stops")
        self.mounts = sensor_mounts(ROOT / self.robot["urdf"])

    def test_catalog_and_compatibility(self):
        self.assertTrue(self.catalog.validate())
        self.catalog.check("boba", "inspection_training", "inspection_stops")
        self.assertTrue(self.catalog.runnable(self.robot, self.arena_info))

    def test_geometry_shared_between_backends(self):
        bullet = FakePyBullet()
        result = self.arena.add_pybullet(bullet)
        self.assertEqual(set(result), {shape["id"] for shape in self.arena.shapes()})
        world = ET.Element("mujoco")
        worldbody = ET.SubElement(world, "worldbody")
        ET.SubElement(worldbody, "geom", name="old_decoration")
        self.arena.add_mujoco(world)
        self.assertIsNone(world.find(".//geom[@name='old_decoration']"))
        self.assertEqual(len(bullet.bodies), len(world.findall("worldbody/geom")))
        for shape, body in zip(self.arena.shapes(), bullet.bodies):
            self.assertEqual(body["basePosition"], shape["position"])
            geom = world.find(f".//geom[@name='arena_{shape['id']}']")
            self.assertIsNotNone(geom)
            dimensions = [float(value) * 2 for value in geom.get("size").split()]
            self.assertTrue(all(abs(first - second) < 1e-8 for first, second in zip(dimensions, shape["dimensions"])))
            if not shape["collision"]:
                self.assertEqual(geom.get("contype"), "0")

    def test_line_sensor_uses_manifest(self):
        left = self.mounts["line_left"]
        self.assertFalse(self.arena.line_detected(-1.15, -.65, 0, left))
        self.assertTrue(self.arena.line_detected(-.52 - left[0], -.65, 0, left, "marker_0"))
        self.assertFalse(self.arena.line_detected(-.52 - left[0], .4, 0, left, "marker_0"))

    def test_sensor_readings_use_obstacles(self):
        world = TrainingWorld(cargo=[], task="inspection_stops")
        world.arena_scene = self.arena
        reading = observe(0, -.65, -.15, 0, 0, 0, 0, 0, 0, 0, self.mounts, world)
        self.assertIsNotNone(reading.ultrasonic_m)
        self.assertLess(reading.ultrasonic_m, 1)

    def test_unknown_shape_is_rejected(self):
        manifest = copy.deepcopy(self.arena_info)
        manifest["zones"][0]["shape"] = "hexagon"
        with self.assertRaises(ValueError):
            ArenaScene(manifest)

    def test_unknown_check_is_rejected(self):
        task = copy.deepcopy(self.task)
        task["grading"]["checks"].append({"type": "always_true"})
        with self.assertRaises(ValueError):
            validate_grading(task, self.arena)

    def test_cli_builds_declarative_scene_command(self):
        command = [sys.executable, str(ROOT / "scripts/platform.py"), "run", "--robot", "boba",
                   "--arena", "inspection_training", "--task", "inspection_stops", "--engine", "mujoco", "--dry-run"]
        result = subprocess.run(command, text=True, capture_output=True, check=True)
        self.assertIn("--scene-config", result.stdout)
        self.assertIn("--task-config", result.stdout)
        program = "solutions/inspection_stops.py" if (ROOT / "solutions").is_dir() else "template.py"
        self.assertIn(program, result.stdout)


if __name__ == "__main__":
    unittest.main()
