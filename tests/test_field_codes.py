import importlib.util
import unittest
from pathlib import Path

from robo_sim.platform.box_code import box_arena
from robo_sim.platform.catalog import Catalog

ROOT = Path(__file__).resolve().parents[1]


class FieldCodeTests(unittest.TestCase):
    @unittest.skipUnless((ROOT / "solutions").is_dir(), "Requires author solutions")
    def test_solutions_read_the_printed_marks(self):
        catalog = Catalog()
        arena = catalog.get("arenas", "box_reader")
        for task in catalog.list("tasks"):
            if task["arena"] != arena["id"]:
                continue
            spec = importlib.util.spec_from_file_location("solution", ROOT / task["example_program"])
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            for seed in range(64):
                with self.subTest(task=task["id"], seed=seed):
                    field, answers = box_arena(arena, task, seed)
                    marks = {line["id"] for line in field["lines"]}
                    bits = "".join("1" if f"bit_{i}" in marks else "0" for i in range(10))
                    self.assertIn(module.Program().decode(bits), answers)
