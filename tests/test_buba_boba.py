import json
import sys
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robo_sim.platform.catalog import Catalog
from robo_sim.platform.api import Robot
from robo_sim.simulators.urdf_to_mjcf import make_world, mesh_assets_from_urdf
from robo_sim.training.sensors import sensor_mounts


class RobotModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = Catalog(ROOT / "catalog")
        cls.buba = cls.catalog.get("robots", "buba")
        cls.boba = cls.catalog.get("robots", "boba")
        cls.buba_path = ROOT / cls.buba["urdf"]
        cls.boba_path = ROOT / cls.boba["urdf"]

    def test_both_robots_have_models_and_engines(self):
        self.assertTrue(self.catalog.validate())
        for robot in (self.buba, self.boba):
            self.assertTrue((ROOT / robot["urdf"]).is_file())
            self.assertEqual(set(robot["backends"]), {"pybullet", "mujoco"})
        self.assertEqual(len(self.catalog.list("robots")), 2)

    def test_buba_has_drive_servo_and_three_skids(self):
        root = ET.parse(self.buba_path).getroot()
        self.assertEqual(root.get("name"), "buba")
        joints = {joint.get("name"):joint for joint in root.findall("joint")}
        self.assertEqual(joints["servo_joint"].get("type"), "revolute")
        self.assertNotIn("lift_joint", joints)
        for name in ("left_wheel_joint", "right_wheel_joint"):
            self.assertEqual(joints[name].get("type"), "continuous")
        for name in ("support_front_left_joint", "support_front_right_joint", "support_rear_joint"):
            self.assertEqual(joints[name].get("type"), "fixed")
        self.assertEqual(len(root.findall("link")), 7)
        self.assertEqual(len(root.findall("joint")), 6)

    def test_supports_and_wheels_touch_same_plane(self):
        root = ET.parse(self.buba_path).getroot()
        for joint in root.findall("joint"):
            name = joint.get("name")
            if name in ("left_wheel_joint", "right_wheel_joint"):
                z = float(joint.find("origin").get("xyz").split()[2])
                bottom = .052 + z - .0314
                self.assertAlmostEqual(bottom, 0, places=6)
            if name.startswith("support_"):
                z = float(joint.find("origin").get("xyz").split()[2])
                self.assertAlmostEqual(.052 + z - .010, 0, places=6)

    def test_robot_types_have_distinct_mechanisms(self):
        root = ET.parse(self.boba_path).getroot()
        joints = {joint.get("name") for joint in root.findall("joint")}
        self.assertIn("lift_joint", joints)
        self.assertNotIn("servo_joint", joints)
        self.assertIn("servo", self.buba["actions"])
        self.assertIn("lift", self.boba["actions"])

    def test_buba_mounts_support_current_sensors(self):
        mounts = sensor_mounts(self.buba_path)
        self.assertEqual(set(mounts), {
            "ultrasonic_body", "infrared_sensor", "line_left", "line_right", "imu_board", "oled_display"
        })

    def test_mjcf_contains_free_base_and_servo(self):
        scene = ET.fromstring(make_world(self.buba_path, initial_height=.052))
        self.assertEqual(scene.find(".//freejoint").get("name"), "base_freejoint")
        names = {item.get("name") for item in scene.findall("./actuator/*")}
        self.assertEqual(names, {"left_wheel_motor", "right_wheel_motor", "servo_motor"})
        kinds = {item.get("name"): item.get("type") for item in scene.findall(".//joint")}
        self.assertEqual(kinds["servo_joint"], "hinge")
        self.assertNotIn("lift_joint", kinds)
        collision_spheres = [geom for geom in scene.findall(".//geom") if
                             "support_" in geom.get("name", "") and "_collision_" in geom.get("name", "")]
        self.assertEqual(len(collision_spheres), 3)
        self.assertTrue(all(item.get("friction").startswith("0.02") for item in collision_spheres))

    def test_student_commands_servo_and_drive(self):
        observation = SimpleNamespace(servo_rad=.0, line_left=False, time_s=.0)
        robot = Robot(observation, self.buba)
        robot.drive(.1)
        robot.servo(.5)
        self.assertAlmostEqual(robot.command().servo_rad, self.buba["actions"]["servo"]["max_rad"])
        self.assertAlmostEqual(robot.command().left_wheel_rad_s, .1/.0314)
        with self.assertRaises(ValueError):
            robot.lift(.1)

    def test_buba_is_available_for_training_tasks(self):
        for task in ("inspection_stops", "clamp_delivery", "tower_top", "warehouse_sort"):
            self.assertIn("buba", self.catalog.get("tasks", task)["robots"])
            self.catalog.check("buba", self.catalog.get("tasks", task)["arena"], task)
        with self.assertRaises(ValueError):
            self.catalog.check("buba", "fork_bench", "fork_delivery")

    def test_mujoco_compiles_and_servo_moves_when_available(self):
        try:
            import mujoco
        except ImportError:
            self.skipTest("MuJoCo unavailable")
        model = mujoco.MjModel.from_xml_string(make_world(self.buba_path, initial_height=.052),
                                               assets=mesh_assets_from_urdf(self.buba_path))
        self.assertEqual(model.nv, 9)
        self.assertEqual(model.nu, 3)
        data = mujoco.MjData(model)
        data.ctrl[model.actuator("servo_motor").id] = .5
        for _ in range(350):
            mujoco.mj_step(model,data)
        value = data.qpos[model.jnt_qposadr[model.joint("servo_joint").id]]
        self.assertGreater(value, .1)

    def test_pybullet_loads_and_servo_moves_when_available(self):
        try:
            import pybullet as p
        except ImportError:
            self.skipTest("PyBullet unavailable")
        connection = p.connect(p.DIRECT)
        try:
            p.setGravity(0,0,-9.81)
            p.setTimeStep(.005)
            robot = p.loadURDF(str(self.buba_path), [0,0,.052], useFixedBase=False,
                               flags=p.URDF_USE_INERTIA_FROM_FILE)
            names={p.getJointInfo(robot,i)[1].decode(): i for i in range(p.getNumJoints(robot))}
            self.assertIn("servo_joint",names)
            self.assertEqual(p.getNumJoints(robot),6)
            for _ in range(350):
                p.setJointMotorControl2(robot, names["servo_joint"], p.POSITION_CONTROL,
                                        targetPosition=.5, force=1.5, maxVelocity=2.5)
                p.stepSimulation()
            self.assertGreater(p.getJointState(robot,names["servo_joint"])[0],.1)
        finally:
            p.disconnect()


if __name__ == "__main__":
    unittest.main()
