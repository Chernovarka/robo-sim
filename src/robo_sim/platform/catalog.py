import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]


def robot_task(task, robot_id):
    settings = task.get("robot_settings", {}).get(robot_id, {})
    allowed = {"start", "equipment", "requires", "duration_s", "arena_setup"}
    if settings.keys() - allowed:
        raise ValueError(f"Unknown task settings for {robot_id}")
    return {**task, **settings}


class Catalog:
    def __init__(self, directory=None):
        self.directory = Path(directory) if directory is not None else ROOT / "catalog"

    def list(self, kind):
        if kind not in ("robots", "arenas", "tasks", "components"):
            raise ValueError(f"Unknown catalog kind: {kind}")
        patterns = {"arenas": "arenas/*/arena.json", "tasks": "arenas/*/tasks/*/task.json"}
        paths = self.directory.glob(patterns.get(kind, f"{kind}/*.json"))
        items = [self._read(path) for path in paths]
        if kind == "tasks":
            return sorted(items, key=lambda item: (item.get("demo_order", math.inf), item["id"]))
        return sorted(items, key=lambda item: item["id"])

    def arena_path(self, arena_id):
        return self.directory / "arenas" / arena_id / "arena.json"

    def task_path(self, task):
        return self.arena_path(task["arena"]).parent / "tasks" / task["id"] / "task.json"

    def get(self, kind, item_id):
        items = [item for item in self.list(kind) if item["id"] == item_id]
        if len(items) != 1:
            raise ValueError(f"Unknown or duplicated {kind} id: {item_id}")
        return items[0]

    def _read(self, path):
        item = json.loads(path.read_text(encoding="utf-8"))
        expected = path.parent.name if path.name in ("task.json", "arena.json") else path.stem
        if not isinstance(item, dict) or item.get("id") != expected:
            raise ValueError(f"Invalid manifest id: {path}")
        if "demo_order" in item and (type(item["demo_order"]) is not int or item["demo_order"] < 1):
            raise ValueError(f"Invalid demonstration order: {path}")
        if path.name == "task.json" and item.get("arena") != path.parents[2].name:
            raise ValueError(f"Task is stored under the wrong arena: {path}")
        if item.get("schema_version") != 1:
            raise ValueError(f"Unsupported manifest version: {path}")
        return item

    def validate(self):
        for kind in ("robots", "arenas", "tasks", "components"):
            items = self.list(kind)
            identifiers = [item["id"] for item in items]
            if len(identifiers) != len(set(identifiers)):
                raise ValueError(f"Duplicate identifiers in {kind}")
        for robot in self.list("robots"):
            if not isinstance(robot.get("sensors"), dict) or not isinstance(robot.get("actions"), dict):
                raise ValueError(f"Missing devices in {robot['id']}")
            for component_id in robot.get("components", []):
                self.get("components", component_id)
            if robot.get("urdf") is not None:
                path = (ROOT / robot["urdf"]).resolve()
                if not path.is_relative_to(ROOT) or not path.exists():
                    raise ValueError(f"Missing robot model: {robot['urdf']}")
        from robo_sim.platform.scene import ArenaScene
        from robo_sim.platform.grading import validate_grading
        for arena in self.list("arenas"):
            if arena.get("runner") == "scene_v1":
                ArenaScene(arena)
            elif arena.get("runner") != "legacy_training_v6":
                raise ValueError(f"Unknown arena runner: {arena['id']}")
        for task in self.list("tasks"):
            arena = self.get("arenas", task["arena"])
            if set(task.get("robot_settings", {})) - set(task.get("robots", [])):
                raise ValueError(f"Settings for undeclared robot in {task['id']}")
            if not task.get("robots"):
                raise ValueError(f"No compatible robots declared for {task['id']}")
            if task.get("runner") in ("scene_v1", "warehouse_v1"):
                if arena.get("runner") != "scene_v1":
                    raise ValueError(f"Task {task['id']} requires a scene_v1 arena")
                scene = ArenaScene(arena, task)
                if task["runner"] == "warehouse_v1":
                    from robo_sim.platform.grading import validate_warehouse
                    validate_warehouse(task, scene)
                else:
                    validate_grading(task, scene)
                start = task.get("start", {})
                for coordinate in ("x", "y", "yaw_rad"):
                    if not isinstance(start.get(coordinate), (float, int)):
                        raise ValueError(f"Task {task['id']} has no numeric start {coordinate}")
                if abs(start["x"]) >= scene.size[0] / 2 or abs(start["y"]) >= scene.size[1] / 2:
                    raise ValueError(f"Task {task['id']} starts outside its arena")
                if not isinstance(task.get("duration_s"), (float, int)) or task["duration_s"] <= 0:
                    raise ValueError(f"Task {task['id']} needs a positive duration")
            for filename in ("README.md", "template.py"):
                if not self.task_path(task).with_name(filename).is_file():
                    raise ValueError(f"Missing {filename} for task {task['id']}")
            references = task.get("reference_programs", {})
            if references and set(references) != set(task["robots"]):
                raise ValueError(f"Every robot requires a reference program: {task['id']}")
            if "demo_order" in task:
                example = self.task_path(task).with_name("example.py")
                expected = Path("catalog") / example.relative_to(self.directory)
                if not example.is_file() or task.get("example_program") != expected.as_posix():
                    raise ValueError(f"Missing demo program: {task['id']}")
            elif (ROOT / "solutions").is_dir():
                paths = list(references.values())
                if task.get("example_program"):
                    paths.append(task["example_program"])
                if not paths:
                    raise ValueError(f"Missing reference program for {task['id']}")
                for name in paths:
                    path = (ROOT / name).resolve()
                    if not path.is_relative_to(ROOT / "solutions") or not path.is_file():
                        raise ValueError(f"Missing reference program: {name}")
            for robot_id in task["robots"]:
                self.check(robot_id, task["arena"], task["id"])
        return True

    def check(self, robot_id, arena_id, task_id):
        robot = self.get("robots", robot_id)
        arena = self.get("arenas", arena_id)
        task = self.get("tasks", task_id)
        if task["arena"] != arena_id:
            raise ValueError(f"Task {task_id} uses arena {task['arena']}, not {arena_id}")
        if robot_id not in task["robots"]:
            raise ValueError(f"Task {task_id} does not support robot {robot_id}")
        task = robot_task(task, robot_id)
        if robot_id in task.get("robot_settings", {}):
            from robo_sim.platform.scene import ArenaScene
            from robo_sim.platform.grading import validate_grading
            scene = ArenaScene(arena, task)
            start = task["start"]
            if not all(math.isfinite(start[key]) for key in ("x", "y", "yaw_rad")) or any(
                    abs(start[axis]) >= limit / 2 for axis, limit in zip(("x", "y"), scene.size)):
                raise ValueError(f"Invalid start for {robot_id} in {task_id}")
            if not math.isfinite(task["duration_s"]) or task["duration_s"] <= 0:
                raise ValueError(f"Invalid duration for {robot_id} in {task_id}")
            if task["runner"] == "warehouse_v1":
                from robo_sim.platform.grading import validate_warehouse
                validate_warehouse(task, scene)
            else:
                validate_grading(task, scene)
        from robo_sim.platform.equipment import equipment_actions
        robot["actions"].update(equipment_actions(task, robot))
        for category, available in (("sensors", robot["sensors"]), ("actions", robot["actions"])):
            missing = set(task["requires"].get(category, [])) - set(available)
            if missing:
                raise ValueError(f"Robot lacks {category}: {', '.join(sorted(missing))}")
        return robot, arena, task

    def runnable(self, robot, arena):
        return (robot.get("urdf") is not None
                and robot.get("runner") in ("legacy_training_v6", "robot_runtime_v1")
                and arena.get("runner") in ("legacy_training_v6", "scene_v1"))
