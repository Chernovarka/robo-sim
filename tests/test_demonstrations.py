import ast
import unittest

from robo_sim.platform.catalog import Catalog
from robo_sim.platform.grading import grade_task
from robo_sim.platform.scene import ArenaScene


class DemonstrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = Catalog()
        cls.tasks = cls.catalog.list("tasks")

    def test_examples_precede_tasks_and_show_every_device(self):
        demos = [task for task in self.tasks if "demo_order" in task]
        self.assertGreaterEqual(len(demos), 10)
        self.assertEqual(self.tasks[:len(demos)], demos)
        for robot in self.catalog.list("robots"):
            sensors, actions = set(), set()
            for task in demos:
                if robot["id"] not in task["robots"]:
                    continue
                path = self.catalog.task_path(task).with_name("example.py")
                for call in ast.walk(ast.parse(path.read_text())):
                    if not isinstance(call, ast.Call) or not isinstance(call.func, ast.Attribute):
                        continue
                    if not isinstance(call.func.value, ast.Name) or call.func.value.id != "robot":
                        continue
                    if call.func.attr == "read":
                        sensors.add(call.args[0].value)
                    else:
                        actions.add(call.func.attr)
            self.assertEqual(sensors, set(robot["sensors"]))
            self.assertEqual(actions, set(robot["actions"]) | {"stop"})

    def grade(self, task_id, readings, text="", signals=None):
        task = self.catalog.get("tasks", task_id)
        scene = ArenaScene(self.catalog.get("arenas", task["arena"]), task)
        records = []
        for i in range(81):
            t = i / 20
            records.append(dict(time_s=t, world=dict(x=0, y=0), observation=readings,
                                command=dict(leds=signals(t) if signals else [False]*3), display=text))
        return grade_task(task, scene, records, "complete", {})["success"]

    def test_sensor_must_reach_requested_height(self):
        self.assertFalse(self.grade("demo_lift", {"lift_m": 0.02}))
        self.assertTrue(self.grade("demo_lift", {"lift_m": 0.1}))

    def test_screen_requires_measurement_in_centimetres(self):
        self.assertFalse(self.grade("demo_screen", {"infrared_m": None}, "0"))
        self.assertFalse(self.grade("demo_screen", {"infrared_m": .45}, "0.45"))
        self.assertTrue(self.grade("demo_screen", {"infrared_m": .45}, "45"))

    def test_final_indicator_alone_is_insufficient(self):
        self.assertFalse(self.grade("demo_lights", {}, signals=lambda t: [False, False, True]))
        self.assertTrue(self.grade("demo_lights", {}, signals=lambda t: [t < 1, 1 <= t < 2, t >= 2]))
