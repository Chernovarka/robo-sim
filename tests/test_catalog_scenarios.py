import hashlib
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robo_sim.platform.catalog import Catalog
from robo_sim.training.sensors import observe, sensor_mounts


class CatalogScenarioTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = Catalog(ROOT / "catalog")
        cls.robot = cls.catalog.get("robots", "boba")
        cls.mounts = sensor_mounts(ROOT / cls.robot["urdf"])

    def test_catalog(self):
        self.assertTrue(self.catalog.validate())
        self.assertEqual(self.catalog.get("robots", "buba")["backends"], ["pybullet", "mujoco"])

    def test_cli_scenario_alias(self):
        command = [sys.executable, str(ROOT / "scripts/platform.py"), "run",
                   "--simulator", "mujoco", "--scenario", "inspection_stops",
                   "--robot", "boba", "--dry-run"]
        result = subprocess.run(command, text=True, capture_output=True, check=True)
        self.assertIn("--scene-config", result.stdout)
        self.assertIn("--task-config", result.stdout)
        self.assertIn("inspection_stops.py" if (ROOT / "solutions").is_dir() else "template.py", result.stdout)


if __name__ == "__main__":
    unittest.main()
