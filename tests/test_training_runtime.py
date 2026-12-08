import math
import sys
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts/robot_demo"))

from robo_sim.simulators.urdf_to_mjcf import make_world
from robo_sim.training.interface import Command, Observation, limited
from robo_sim.training.sensors import observe, sensor_mounts
from robo_sim.training.world import Cargo, TrainingWorld, FORK_CARGO_X
from shared import URDF


class TrainingRuntimeTests(unittest.TestCase):
    def test_devices_and_visible_supports(self):
        robot = ET.parse(URDF).getroot()
        names = {visual.get("name") for visual in robot.findall("./link[@name='base_link']/visual")}
        required = {"ultrasonic_body", "infrared_sensor", "line_left", "line_right", "imu_board", "oled_display"}
        self.assertTrue(required.issubset(names))
        self.assertIsNotNone(robot.find("./link[@name='front_support']/visual[@name='front_support_cup']"))
        self.assertIsNotNone(robot.find("./link[@name='rear_support']/visual[@name='rear_support_ball']"))

    def test_interface_contains_no_hidden_world_state(self):
        world = TrainingWorld()
        reading = observe(0, 0, 0, 0, 0, 2 * math.pi, -2 * math.pi, 4, -4, 0,
                          sensor_mounts(URDF), world)
        self.assertEqual(reading.left_encoder_ticks, 360)
        self.assertEqual(reading.right_encoder_ticks, -360)
        self.assertEqual(reading.lift_m, 0)
        for name in ("x", "y", "cargo", "target_xy"):
            self.assertFalse(hasattr(reading, name))

    def test_sensor_distance_changes_with_cargo(self):
        world = TrainingWorld([Cargo("box", "hypothesis", 0.7, 0)])
        mounts = sensor_mounts(URDF)
        first = observe(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, mounts, world)
        world.cargo[0].x = 1.1
        second = observe(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, mounts, world)
        self.assertLess(first.ultrasonic_m, second.ultrasonic_m)

    def test_pickup_and_release_are_single_events(self):
        world = TrainingWorld([Cargo("box", "hypothesis", FORK_CARGO_X, 0)])
        world.update(0, 0, 0, 0)
        world.update(0, 0, 0, 0.08)
        self.assertEqual(world.held, "box")
        self.assertEqual(world.pickups, 1)
        world.update(0.50, 0, 0, 0.12)
        self.assertAlmostEqual(world.cargo[0].x, 0.5 + FORK_CARGO_X)
        world.update(0.50, 0, 0, 0.0)
        self.assertEqual(world.placements, 1)
        self.assertIsNone(world.held)
        for _ in range(20):
            world.update(0.50, 0, 0, 0.0)
        self.assertEqual(world.pickups, 1)

    def test_stack_cargo(self):
        world = TrainingWorld([Cargo("top", "hypothesis", FORK_CARGO_X, 0),
                               Cargo("bottom", "discovery", 1.0, 0)])
        world.update(0, 0, 0, 0.08)
        self.assertEqual(world.held, "top")
        world.update(1.0 - FORK_CARGO_X, 0, 0, 0.12)
        world.update(1.0 - FORK_CARGO_X, 0, 0, 0.0)
        for _ in range(60):
            world.update(1.0 - FORK_CARGO_X, 0, 0, 0.0)
        self.assertEqual(world.placements, 1)
        self.assertAlmostEqual(world.cargo[0].z, 0.15, places=5)

    def test_command_limits(self):
        command = limited(Command(18, -30, 1.0, "Тест" * 20))
        self.assertEqual(command.left_wheel_rad_s, 10)
        self.assertEqual(command.right_wheel_rad_s, -10)
        self.assertEqual(command.lift_m, 0.16)
        self.assertLessEqual(len(command.display_text), 32)

    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_example_is_observation_driven(self):
        from solutions.legacy_demo import ExampleProgram

        program = ExampleProgram()
        reading = Observation(0, 0, 0, 0, 0, 1.0, None, False, False, 0, 0, 0)
        self.assertGreater(program.step(reading).left_wheel_rad_s, 0)
        reading.infrared_m = 0.19
        reading.time_s = 1
        self.assertGreater(program.step(reading).lift_m, 0)
        self.assertEqual(program.phase, "raise")

    def test_mjcf_has_three_actuators(self):
        scene = ET.fromstring(make_world(URDF))
        names = {node.get("name") for node in scene.findall("actuator/*")}
        self.assertEqual(names, {"left_wheel_motor", "right_wheel_motor", "lift_motor"})


if __name__ == "__main__":
    unittest.main()
