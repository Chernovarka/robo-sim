import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class PhysicalDeliveryTests(unittest.TestCase):
    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_one_cube_supported_by_both_pads_then_released(self):
        with tempfile.TemporaryDirectory() as directory:
            for engine in ("mujoco", "pybullet"):
                with self.subTest(engine=engine):
                    output = Path(directory) / (engine + ".json")
                    subprocess.run([sys.executable, "scripts/platform.py", "run", "--engine", engine,
                                    "--robot", "buba", "--task", "clamp_delivery", "--output", str(output)],
                                   cwd=ROOT, capture_output=True, check=True)
                    result = json.loads(output.read_text())
                    self.assertTrue(result["grade"]["success"])
                    self.assertEqual(result["drive_model"], "rigid")
                    self.assertEqual(result["cargo_state"]["pickups"], 1)
                    self.assertEqual(result["cargo_state"]["placements"], 1)
                    poses = [record["world"] for record in result["history"]]
                    self.assertGreater(min(p["clearance_m"] for p in poses), -.0015)
                    self.assertFalse(any(poses[-1]["pad_contacts"]))
                    self.assertAlmostEqual(poses[-1]["clearance_m"], 0, delta=.001)


    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_three_cubes_ride_on_the_tray_and_slide_to_floor(self):
        with tempfile.TemporaryDirectory() as directory:
            for engine in ("mujoco", "pybullet"):
                with self.subTest(engine=engine):
                    output = Path(directory) / (engine + ".json")
                    subprocess.run([sys.executable, "scripts/platform.py", "run", "--engine", engine,
                                    "--robot", "buba", "--task", "cube_delivery_triple", "--output", str(output)],
                                   cwd=ROOT, capture_output=True, check=True)
                    result = json.loads(output.read_text())
                    self.assertTrue(result["grade"]["success"], result["grade"])
                    self.assertEqual(result["grade"]["score"], 5)
                    self.assertEqual(result["drive_model"], "rigid")
                    self.assertFalse(any(item["command"]["clamp_closed"] for item in result["history"]))
                    final = result["history"][-1]["world"]
                    for identifier, grip in final["grip"].items():
                        self.assertGreater(min(item["world"]["grip"][identifier]["clearance_m"]
                                               for item in result["history"]), -.0015)
                        self.assertFalse(grip["supported"])
                        self.assertAlmostEqual(grip["clearance_m"], 0, delta=.0015)
                        self.assertTrue(any(item["world"]["grip"][identifier]["supported"]
                                            for item in result["history"]))
