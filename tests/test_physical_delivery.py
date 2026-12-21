import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class PhysicalDeliveryTests(unittest.TestCase):
    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_frame_pushes_cube_on_floor_without_clamping(self):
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
                    self.assertEqual(result["cargo_state"]["pickups"], 0)
                    for record in result["history"]:
                        self.assertFalse(record["command"]["clamp_closed"])
                        self.assertAlmostEqual(record["world"]["cargo"][0]["z"], .02, delta=.0015)
                    self.assertGreater(result["history"][-1]["world"]["cargo"][0]["x"], .25)

    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_three_cubes_ride_on_the_blade_and_slide_to_floor(self):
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
                    self.assertEqual(result["cargo_state"]["pickups"], 3)
                    self.assertEqual(result["cargo_state"]["placements"], 3)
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

    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_small_cube_gets_support_from_the_fork_and_is_released(self):
        with tempfile.TemporaryDirectory() as directory:
            for engine in ("mujoco", "pybullet"):
                with self.subTest(engine=engine):
                    output = Path(directory) / f"fork-{engine}.json"
                    subprocess.run([sys.executable, "scripts/platform.py", "run", "--engine", engine,
                                    "--robot", "boba", "--task", "cube_delivery_single", "--output", str(output)],
                                   cwd=ROOT, capture_output=True, check=True)
                    result = json.loads(output.read_text())
                    self.assertTrue(result["grade"]["success"], result["grade"])
                    samples = [r["world"]["grip"]["green_1"] for r in result["history"]]
                    self.assertFalse(samples[0]["supported"])
                    self.assertTrue(any(s["supported"] and s["clearance_m"] >= .058 for s in samples))
                    self.assertFalse(samples[-1]["supported"])
                    self.assertAlmostEqual(samples[-1]["clearance_m"], .049, delta=.0015)
                    self.assertFalse(result["display"])

    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_top_cube_falls_without_tipping_the_base(self):
        with tempfile.TemporaryDirectory() as directory:
            for engine in ("mujoco", "pybullet"):
                with self.subTest(engine=engine):
                    output = Path(directory) / f"tower-{engine}.json"
                    subprocess.run([sys.executable, "scripts/platform.py", "run", "--engine", engine,
                                    "--robot", "buba", "--task", "tower_top", "--output", str(output)],
                                   cwd=ROOT, capture_output=True, check=True)
                    result = json.loads(output.read_text())
                    self.assertTrue(result["grade"]["success"], result["grade"])
                    self.assertGreater(result["boundary_contacts"]["floor"]["distance_m"], -.0015)
                    self.assertTrue(all("base" in record["world"]["cargo_up_z"]
                                        for record in result["history"]))
