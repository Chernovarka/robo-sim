import math
import sys
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robo_sim.platform.api import ProgramAdapter, Robot
from robo_sim.platform.catalog import Catalog


class PlatformTests(unittest.TestCase):
    def setUp(self):
        self.catalog = Catalog(ROOT / "catalog")
        self.profile = self.catalog.get("robots", "boba")
        self.observation = SimpleNamespace(
            time_s=0.1, left_encoder_ticks=25, right_encoder_ticks=26,
            left_wheel_rad_s=0, right_wheel_rad_s=0, ultrasonic_m=0.6,
            infrared_m=None, line_left=True, line_right=False,
            yaw_rad=0.1, yaw_rate_rad_s=0, lift_m=0.01
        )

    def test_catalog_validation(self):
        self.assertTrue(self.catalog.validate())

    def test_catalog_has_two_robots(self):
        robots = self.catalog.list("robots")
        self.assertEqual({robot["id"] for robot in robots}, {"boba", "buba"})

    def test_component_references(self):
        self.assertGreaterEqual(len(self.catalog.list("components")), 5)
        for robot in self.catalog.list("robots"):
            for component_id in robot["components"]:
                self.assertEqual(self.catalog.get("components", component_id)["id"], component_id)

    def test_display_name_is_not_compatibility_constraint(self):
        with tempfile.TemporaryDirectory() as folder:
            destination = Path(folder)
            import shutil
            shutil.copytree(ROOT / "catalog", destination, dirs_exist_ok=True)
            arena = destination / "arenas/fork_bench/arena.json"
            value = json.loads(arena.read_text(encoding="utf-8"))
            value["name"] = "Новая подпись поля"
            arena.write_text(json.dumps(value, ensure_ascii=False), encoding="utf-8")
            self.assertTrue(Catalog(destination).validate())

    def test_buba_is_runnable_on_training_arena(self):
        self.assertTrue(self.catalog.runnable(self.catalog.get("robots", "buba"),
                                               self.catalog.get("arenas", "inspection_training")))

    def test_task_checks_capabilities(self):
        self.catalog.check("boba", "fork_bench", "fork_delivery")
        with self.assertRaises(ValueError):
            self.catalog.check("buba", "fork_bench", "fork_delivery")

    def test_stalled_wheels_do_not_count_as_parking(self):
        from robo_sim.platform.grading import stopped
        records = [{"time_s": t, "world": {"x": 0, "y": 0}} for t in (0, .2)]
        records[-1]["command"] = {"left_wheel_rad_s": 2, "right_wheel_rad_s": 2}
        self.assertFalse(stopped(records, .05))
        records[-1]["command"] = {"left_wheel_rad_s": 0, "right_wheel_rad_s": 0}
        self.assertTrue(stopped(records, .05))

    def test_delivery_uses_the_selected_robot_setup(self):
        from robo_sim.platform.scene import ArenaScene
        for robot in ("buba", "boba"):
            _, arena, task = self.catalog.check(robot, "cube_delivery", "cube_delivery_single")
            scene = ArenaScene(arena, task)
            self.assertEqual("dock_1_left" in scene.obstacles, robot == "boba")
            self.assertEqual("lift" in task["requires"]["actions"], robot == "boba")
            self.assertEqual(task["equipment"] == "scoop_tray", robot == "buba")

    def test_read_only_installed_sensors(self):
        robot = Robot(self.observation, self.profile)
        self.assertEqual(robot.read("distance.front"), 0.6)
        self.assertTrue(robot.read("line.left"))
        with self.assertRaises(ValueError):
            robot.read("position.x")

    def test_drive_is_physical_velocity_not_voltage(self):
        robot = Robot(self.observation, self.profile)
        robot.drive(0.2)
        command = robot.command()
        self.assertAlmostEqual(command.left_wheel_rad_s, 4.0)
        self.assertAlmostEqual(command.right_wheel_rad_s, 4.0)

    def test_turn_converts_to_wheels(self):
        robot = Robot(self.observation, self.profile)
        robot.drive(0, 1)
        command = robot.command()
        self.assertAlmostEqual(command.left_wheel_rad_s, -0.244 / 0.1)
        self.assertAlmostEqual(command.right_wheel_rad_s, 0.244 / 0.1)

    def test_drive_saturation_preserves_curvature(self):
        robot = Robot(self.observation, self.profile)
        robot.drive(2, 5)
        command = robot.command()
        self.assertLessEqual(abs(command.left_wheel_rad_s), 10)
        self.assertLessEqual(abs(command.right_wheel_rad_s), 10)
        self.assertTrue(math.isfinite(command.left_wheel_rad_s))

    def test_lift_and_display(self):
        robot = Robot(self.observation, self.profile)
        robot.lift(1)
        robot.display("A" * 50)
        self.assertEqual(robot.command().lift_m, 0.16)
        self.assertEqual(len(robot.command().display_text), 32)

    def test_program_adapter(self):
        class Program:
            def step(self, robot):
                if robot.read("line.left"):
                    robot.stop()
                    robot.display("Линия")
        adapter = ProgramAdapter(Program(), self.profile)
        command = adapter.step(self.observation)
        self.assertEqual(command.left_wheel_rad_s, 0)
        self.assertEqual(command.display_text, "Линия")

    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_runner_loads_student_api(self):
        sys.path.insert(0, str(ROOT / "scripts/robot_demo"))
        import train
        program = train.load_program(ROOT / "solutions/fork_delivery.py", "fork_delivery")
        self.assertIsInstance(program, ProgramAdapter)
        command = program.step(self.observation)
        self.assertEqual(command.lift_m, 0.09)
        self.assertEqual(command.left_wheel_rad_s, 0)


if __name__ == "__main__":
    unittest.main()
