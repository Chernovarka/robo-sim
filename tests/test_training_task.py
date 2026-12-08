import json
import sys
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts/robot_demo"))

from robo_sim.simulators.urdf_to_mjcf import make_world
from robo_sim.training.interface import limited
from robo_sim.training.placement import grade
from robo_sim.training.scene import add_mujoco
from robo_sim.training.sensors import observe, sensor_mounts
from robo_sim.training.world import TrainingWorld, FORK_CARGO_X, FORK_TOP_Z, FORK_JOINT_Z, TASK1_START_X, TASK1_LINE_X
from shared import URDF
from train import json_scalar


class TrainingTaskTests(unittest.TestCase):
    def test_initial_cargo_is_held(self):
        world = TrainingWorld(task="crate_placement")
        self.assertEqual(world.held, "cargo_1")
        self.assertEqual(world.pickups, 0)
        self.assertEqual(world.placements, 0)
        world.update(TASK1_START_X, 0, 0, 0.12)
        self.assertGreater(world.cargo[0].z, 0.15)

    def test_cargo_rests_above_horizontal_tines(self):
        world = TrainingWorld(task="crate_placement")
        world.update(TASK1_START_X, 0, 0, 0.12)
        cargo_bottom = world.cargo[0].z - 0.05
        tine_top = 0.105 + FORK_JOINT_Z + FORK_TOP_Z + 0.12
        self.assertAlmostEqual(cargo_bottom, tine_top, places=6)
        self.assertAlmostEqual(world.cargo[0].x, TASK1_START_X + FORK_CARGO_X)

    def test_release_once(self):
        world = TrainingWorld(task="crate_placement")
        world.update(-0.89, 0, 0, 0.12)
        world.update(-0.89, 0, 0, 0.0)
        for _ in range(40):
            world.update(-0.89, 0, 0, 0.0)
        self.assertIsNone(world.held)
        self.assertEqual(world.placements, 1)
        self.assertEqual(world.pickups, 0)
        self.assertAlmostEqual(world.cargo[0].z, 0.05)

    def test_grade_rejects_moving_robot(self):
        world = TrainingWorld(task="crate_placement")
        world.update(TASK1_LINE_X - FORK_CARGO_X, 0, 0, 0.12)
        world.update(TASK1_LINE_X - FORK_CARGO_X, 0, 0, 0.0)
        for _ in range(40):
            world.update(-1.5, 0, 0, 0.0)
        self.assertFalse(grade(world, (-1.5, 0), 15, "complete", 0.2)["success"])

    def test_no_repickup_while_near_cargo(self):
        world = TrainingWorld(task="crate_placement")
        world.update(-0.89, 0, 0, 0.12)
        world.update(-0.89, 0, 0, 0)
        for _ in range(20):
            world.update(-0.89, 0, 0, 0.12)
            world.update(-0.89, 0, 0, 0)
        self.assertEqual(world.pickups, 0)
        self.assertEqual(world.placements, 1)

    def test_numpy_bool_serialization(self):
        import numpy as np
        self.assertEqual(json.loads(json.dumps({"line": np.bool_(True)}, default=json_scalar)), {"line": True})

    def test_scene_contains_start_and_line(self):
        scene = ET.fromstring(make_world(URDF))
        add_mujoco(scene)
        self.assertIsNotNone(scene.find(".//geom[@name='start_yellow']"))
        self.assertIsNotNone(scene.find(".//geom[@name='line_50']"))

    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_program_uses_line_sensor_and_finishes_task(self):
        from solutions.legacy_placement import PlacementProgram

        world = TrainingWorld(task="crate_placement")
        program = PlacementProgram()
        mounts = sensor_mounts(URDF)
        x = TASK1_START_X
        wheel_angle = 0.0
        lift = 0.0
        command = None
        for index in range(1200):
            time_s = index * 0.05
            world.update(x, 0, 0, lift, dt=0.05)
            obs = observe(time_s, x, 0, 0, 0, wheel_angle, wheel_angle, 0, 0, lift, mounts, world)
            command = limited(program.step(obs))
            speed = (command.left_wheel_rad_s + command.right_wheel_rad_s) / 2
            wheel_angle += speed * 0.05
            x += speed * 0.05 * 0.05
            lift += max(-0.006, min(0.006, command.lift_m - lift))
            if program.phase == "done" and time_s > 15:
                break
        for _ in range(20):
            world.update(x, 0, 0, lift, dt=0.05)
        self.assertEqual(program.phase, "done")
        self.assertTrue(grade(world, (x, 0), time_s, "complete")["success"])
        self.assertLess(abs(world.cargo[0].x - TASK1_LINE_X), 0.06)


if __name__ == "__main__":
    unittest.main()
