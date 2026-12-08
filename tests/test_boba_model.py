import importlib.util
import math
import sys
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts/robot_demo"))

from robo_sim.simulators.urdf_to_mjcf import make_world
from shared import DT, ROBOT_HEIGHT, URDF


class RobotPrototypeTests(unittest.TestCase):
    def setUp(self):
        self.robot = ET.parse(URDF).getroot()
        self.links = {link.get("name"): link for link in self.robot.findall("link")}
        self.joints = {joint.get("name"): joint for joint in self.robot.findall("joint")}

    def test_link_and_joint_structure(self):
        self.assertEqual(set(self.links), {"base_link", "left_wheel", "right_wheel", "front_support", "rear_support", "lift_carriage"})
        self.assertEqual(self.joints["left_wheel_joint"].get("type"), "continuous")
        self.assertEqual(self.joints["right_wheel_joint"].get("type"), "continuous")
        self.assertEqual(self.joints["front_support_joint"].get("type"), "fixed")
        self.assertEqual(self.joints["rear_support_joint"].get("type"), "fixed")
        lift = self.joints["lift_joint"]
        self.assertEqual(lift.get("type"), "prismatic")
        self.assertEqual(lift.find("axis").get("xyz"), "0 0 1")
        self.assertEqual(float(lift.find("limit").get("upper")), 0.16)
        self.assertEqual(float(lift.find("limit").get("lower")), 0.0)

    def test_mass_and_inertias(self):
        masses = [float(link.find("inertial/mass").get("value")) for link in self.links.values()]
        self.assertAlmostEqual(sum(masses), 2.14)
        self.assertTrue(all(mass > 0 for mass in masses))
        for link in self.links.values():
            tensor = link.find("inertial/inertia")
            self.assertIsNotNone(tensor)
            self.assertTrue(all(float(tensor.get(name)) > 0 for name in ("ixx", "iyy", "izz")))

    def test_mast_carriage_and_forks_are_visible(self):
        base_names = {node.get("name") for node in self.links["base_link"].findall("visual")}
        carriage_names = {node.get("name") for node in self.links["lift_carriage"].findall("visual")}
        for name in ("mast_rail_-1", "mast_rail_1", "mast_top_crossbeam", "lift_drive_housing"):
            self.assertIn(name, base_names)
        for name in ("fork_tine_-1", "fork_tine_1", "carriage_backplate"):
            self.assertIn(name, carriage_names)
        for name in ("front_support", "rear_support"):
            self.assertGreaterEqual(len(self.links[name].findall("visual")), 3)

    def test_support_contacts_align_with_wheels(self):
        self.assertAlmostEqual(ROBOT_HEIGHT - 0.086 - 0.019, 0.0, places=6)
        self.assertAlmostEqual(ROBOT_HEIGHT - 0.055 - 0.05, 0.0, places=6)
        positions = {"base_link": 0.02, "left_wheel": 0, "right_wheel": 0,
                     "front_support": 0.10, "rear_support": -0.105, "lift_carriage": 0.149 + 0.055}
        weighted = sum(float(link.find("inertial/mass").get("value")) * positions[name]
                       for name, link in self.links.items())
        self.assertLess(abs(weighted / 2.14), 0.105)

    def test_mjcf_preserves_visual_and_collision(self):
        scene = ET.fromstring(make_world(URDF))
        visuals = scene.findall(".//geom[@group='1']")
        self.assertEqual(len(visuals), sum(len(link.findall("visual")) for link in self.links.values()))
        self.assertTrue(all(g.get("contype") == "0" and g.get("conaffinity") == "0" for g in visuals))
        self.assertEqual(len(scene.findall(".//geom[@group='3']")),
                         sum(len(link.findall("collision")) for link in self.links.values()))
        self.assertEqual(len(scene.findall(".//geom[@name='floor']")), 1)

    def test_mjcf_joint_and_actuators(self):
        scene = ET.fromstring(make_world(URDF))
        joint = scene.find(".//joint[@name='lift_joint']")
        self.assertIsNotNone(joint)
        self.assertEqual(joint.get("type"), "slide")
        self.assertEqual(joint.get("range"), "0 0.16")
        self.assertEqual(joint.get("axis"), "0 0 1")
        actuators = {node.get("name") for node in scene.findall("actuator/*")}
        self.assertEqual(actuators, {"left_wheel_motor", "right_wheel_motor", "lift_motor"})
        self.assertTrue(all(node.get("pos") is not None for node in scene.findall(".//inertial")))
        self.assertEqual(float(scene.find("option").get("timestep")), DT)

    @unittest.skipUnless(importlib.util.find_spec("mujoco"), "MuJoCo unavailable")
    def test_mujoco_compiles_and_lift_moves(self):
        import mujoco
        model = mujoco.MjModel.from_xml_string(make_world(URDF))
        self.assertEqual(model.nv, 9)
        self.assertEqual(model.nu, 3)
        data = mujoco.MjData(model)
        idx = model.jnt_qposadr[model.joint("base_freejoint").id]
        data.qpos[idx:idx + 7] = [0, 0, ROBOT_HEIGHT, 1, 0, 0, 0]
        data.ctrl[model.actuator("lift_motor").id] = 0.12
        for _ in range(300):
            mujoco.mj_step(model, data)
        lifted = data.qpos[model.jnt_qposadr[model.joint("lift_joint").id]]
        self.assertGreater(lifted, 0.06)

    @unittest.skipUnless(importlib.util.find_spec("pybullet"), "PyBullet unavailable")
    def test_pybullet_compiles_and_lift_moves(self):
        import pybullet as p
        p.connect(p.DIRECT)
        try:
            p.setGravity(0, 0, -9.81)
            p.setTimeStep(DT)
            robot = p.loadURDF(str(URDF), [0, 0, ROBOT_HEIGHT], useFixedBase=False)
            names = {p.getJointInfo(robot, index)[1].decode(): index for index in range(p.getNumJoints(robot))}
            self.assertIn("lift_joint", names)
            for _ in range(300):
                p.setJointMotorControl2(robot, names["lift_joint"], p.POSITION_CONTROL,
                                        targetPosition=0.12, force=40, maxVelocity=0.14)
                p.stepSimulation()
            self.assertGreater(p.getJointState(robot, names["lift_joint"])[0], 0.06)
        finally:
            p.disconnect()


if __name__ == "__main__":
    unittest.main()
