import importlib.util
import math
import subprocess
import sys
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

from robo_sim.platform.api import ProgramAdapter
from robo_sim.platform.catalog import Catalog
from robo_sim.platform.grading import grade_task
from robo_sim.platform.scene import ArenaScene
from robo_sim.training.sensors import observe, sensor_mounts
from robo_sim.training.world import TrainingWorld


ROOT = Path(__file__).resolve().parents[1]


class OfficialTasksTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = Catalog(ROOT / "catalog")

    def run_reference(self, task_id, robot_id):
        if not (ROOT / "solutions").is_dir():
            self.skipTest("Requires author solutions")
        task = self.catalog.get("tasks", task_id)
        robot = self.catalog.get("robots", robot_id)
        arena = ArenaScene(self.catalog.get("arenas", task["arena"]))
        path = ROOT / task["example_program"]
        spec = importlib.util.spec_from_file_location("reference_program", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        program = ProgramAdapter(module.Program(), robot)
        world = TrainingWorld(cargo=[], task=task_id)
        world.arena_scene = arena
        mounts = sensor_mounts(ROOT / robot["urdf"])
        x = task["start"]["x"]
        y = task["start"]["y"]
        yaw = task["start"]["yaw_rad"]
        left_angle = 0.0
        right_angle = 0.0
        left_speed = 0.0
        right_speed = 0.0
        interval = .05
        records = []
        for index in range(round(task["duration_s"] / interval) + 1):
            time = index * interval
            observation = observe(time, x, y, yaw, 0, left_angle, right_angle,
                                  left_speed, right_speed, 0, mounts, world)
            command = program.step(observation)
            records.append({"time_s": time, "world": {"x": x, "y": y, "yaw_rad": yaw},
                            "observation": vars(observation).copy()})
            left_speed = command.left_wheel_rad_s
            right_speed = command.right_wheel_rad_s
            radius = robot["actions"]["drive"]["wheel_radius_m"]
            track = robot["actions"]["drive"]["wheel_track_m"]
            speed = (left_speed + right_speed) * radius / 2
            yaw += (right_speed - left_speed) * radius / track * interval
            x += speed * math.cos(yaw) * interval
            y += speed * math.sin(yaw) * interval
            left_angle += left_speed * interval
            right_angle += right_speed * interval
        return task, arena, records, mounts

    def test_catalog_is_valid(self):
        self.assertTrue(self.catalog.validate())

    def test_buba_is_not_old_forklift(self):
        robot = self.catalog.get("robots", "buba")
        root = ET.parse(ROOT / robot["urdf"]).getroot()
        self.assertEqual(root.get("name"), "buba")
        names = {joint.get("name") for joint in root.findall("joint")}
        self.assertIn("servo_joint", names)
        self.assertNotIn("lift_joint", names)
        visuals = {visual.get("name") for visual in root.findall("./link/visual")}
        self.assertNotIn("controller_board", visuals)
        self.assertNotIn("imu_board_chip", visuals)
        self.assertIn("grip_official", visuals)
        self.assertIn("official_chassis", visuals)
        joints = {joint.get("name"): joint for joint in root.findall("joint")}
        for name in ("left_wheel_joint", "right_wheel_joint"):
            z = float(joints[name].find("origin").get("xyz").split()[2])
            self.assertAlmostEqual(robot["start_height_m"] + z - .0314, 0, places=5)
        for name in ("support_front_left_joint", "support_front_right_joint", "support_rear_joint"):
            z = float(joints[name].find("origin").get("xyz").split()[2])
            self.assertAlmostEqual(robot["start_height_m"] + z - .010, 0, places=5)

    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_reference_programs_for_every_robot(self):
        for task_id in ("cube_delivery_single", "cube_delivery_pair", "cube_delivery_triple"):
            task = self.catalog.get("tasks", task_id)
            self.assertEqual(set(task["reference_programs"]), set(task["robots"]))
            for robot_id in task["robots"]:
                self.assertTrue((ROOT / task["reference_programs"][robot_id]).is_file())

    def test_reference_returns_with_both_robots(self):
        for task_id in ("return_after_70",):
            for robot_id in ("buba", "boba"):
                with self.subTest(task=task_id, robot=robot_id):
                    task, arena, records, mounts = self.run_reference(task_id, robot_id)
                    grade = grade_task(task, arena, records, "complete", mounts, self.catalog.get("robots", robot_id))
                    self.assertTrue(grade["success"], grade)
                    self.assertEqual(grade["score"], 1)

    def test_turn_is_required_after_crossing(self):
        task, arena, records, mounts = self.run_reference("return_after_70", "buba")
        for record in records:
            record["world"]["yaw_rad"] = 0.0
        grade = grade_task(task, arena, records, "complete", mounts, self.catalog.get("robots", "buba"))
        self.assertFalse(grade["checks"]["turn_180"])
        self.assertFalse(grade["success"])

    def test_no_crossing_is_not_success(self):
        task, arena, records, mounts = self.run_reference("return_after_70", "buba")
        for record in records:
            record["world"]["x"] = -0.9
        grade = grade_task(task, arena, records, "complete", mounts, self.catalog.get("robots", "buba"))
        self.assertFalse(grade["checks"]["beyond_70"])
        self.assertFalse(grade["success"])

    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_cli_selects_per_robot_reference(self):
        command = [sys.executable, str(ROOT / "scripts/platform.py"), "run", "--robot", "boba",
                   "--task", "cube_delivery_single", "--engine", "mujoco", "--dry-run"]
        result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, check=True)
        self.assertIn("cube_delivery_single_boba.py", result.stdout)
        self.assertIn("boba.json", result.stdout)
        self.assertIn("cube_delivery/arena.json", result.stdout)


if __name__ == "__main__":
    unittest.main()
