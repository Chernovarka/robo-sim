import argparse
import ast
import json
import re
import shutil
import sys
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "src"))
from robo_sim.platform.catalog import Catalog


def reference(path):
    def expand(match):
        return (root / "solutions" / (match[1] + ".py")).read_text().rstrip()

    return re.sub(r"^from solutions\.(\w+) import \w+$", expand, path.read_text(), flags=re.M)


def pico_example(task, robot, name=None):
    if "demo_order" not in task:
        return None
    folder = catalog.task_path(task).parents[2] / "pico"
    name = name or task["id"]
    program = folder / f"{name}_{robot}.py"
    if not program.exists():
        program = folder / f"{name}.py"
    if not program.is_file():
        return None
    files = {}

    def include_module(path, filename):
        files[filename] = path.read_text(encoding="utf-8")
        for node in ast.walk(ast.parse(files[filename], str(path))):
            if isinstance(node, ast.Import):
                names = [entry.name for entry in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module:
                names = [node.module]
            else:
                continue
            for module in names:
                source = folder / f"{module}.py"
                if source.name not in files and source.is_file():
                    include_module(source, source.name)

    include_module(program, "main.py")
    return files


def starter(template, robot, task):
    actions = robot["actions"]
    lines = [f'{robot["name"]} · {task["duration_s"]:g} с · шаг 0,05 с',
             'robot.drive(0.1) — вперёд, robot.stop() — стоп',
             'robot.drive(0, 0.8) — поворот влево, рад/с']
    if "lift" in actions:
        lines.append(f'robot.lift(0.08) — вилы, 0…{actions["lift"]["max_m"]} м')
    if "servo" in actions:
        arm = "лопатка" if task.get("equipment") == "scoop_tray" else "рамка"
        servo = actions["servo"]
        lines.append(f'robot.servo(-0.4) — {arm}, {servo["min_rad"]}…{servo["max_rad"]} рад')
    if "leds" in actions:
        lines.append('robot.leds(True, False, False) — первый светодиод')
    if "display" in actions:
        lines.append('robot.display("Текст") — вывод на экран')
    sensors = task["requires"]["sensors"]
    lines.extend(f'robot.read("{key}") — {sensor_labels.get(key, key)}' for key in sensors)
    return "".join("# " + line + "\n" for line in lines) + "\n" + template


sensor_labels = {
    "time": "время, с", "orientation.yaw": "курс, рад",
    "orientation.turn_rate": "скорость поворота, рад/с",
    "distance.near": "ИК-датчик, м", "distance.front": "дальномер, м",
    "line.left": "линия слева", "line.right": "линия справа",
    "wheel.left_speed": "левое колесо, рад/с", "wheel.right_speed": "правое колесо, рад/с",
    "encoder.left": "левый энкодер, отсчёты", "encoder.right": "правый энкодер, отсчёты",
    "servo.angle": "угол привода, рад", "lift.height": "высота вил, м",
}
parser = argparse.ArgumentParser()
parser.add_argument("--demos-only", action="store_true", help="Показывать решения только у демонстраций")
options = parser.parse_args()
catalog = Catalog()
catalog.validate()
out = root / "dist"
out.mkdir(exist_ok=True)
tasks = []
for task in catalog.list("tasks"):
    folder = catalog.task_path(task).parent
    variants = {}
    demo = "demo_order" in task
    template = (folder / "template.py").read_text()
    for robot in task["robots"]:
        profile, _, settings = catalog.check(robot, task["arena"], task["id"])
        include = demo or (not options.demos_only and (root / "solutions").is_dir())
        code = None
        if include:
            source = settings.get("reference_programs", {}).get(robot) or settings["example_program"]
            code = reference(root / source)
        variants[robot] = dict(duration=settings["duration_s"], code=code, pico=pico_example(task, robot),
                               controller=pico_example(task, robot, task["id"] + "_control"),
                               scoop=settings.get("equipment") == "scoop_tray",
                               template=starter(template, profile, settings), sensors=profile["sensors"],
                               leds="leds" in profile["actions"])
    tasks.append(dict(id=task["id"], name=task["name"], variants=variants,
                      path=str(folder.relative_to(root)), demo=demo,
                      random="box_rule" in task or "field_rule" in task or task["runner"] == "warehouse_v1",
                      description=(folder / "README.md").read_text().split("## Своя программа")[0].split("## Запуск")[0]))
(out / "tasks.json").write_text(json.dumps(tasks, ensure_ascii=False))
with ZipFile(out / "runtime.zip", "w", ZIP_DEFLATED) as archive:
    for pattern in ("src/robo_sim/**/*.py", "src/robo_sim/robots/**/*.urdf", "src/robo_sim/robots/**/*.stl",
                    "catalog/**/*.json", "catalog/equipment/*.xml",
                    "scripts/robot_demo/train.py", "scripts/robot_demo/shared.py"):
        for path in root.glob(pattern):
            archive.write(path, path.relative_to(root))
    archive.write(root / "web/bridge.py", "mujoco.py")
for name in ("index.html", "app.js", "projects.js", "scene.js", "worker.js", "style.css"):
    shutil.copy(root / "web" / name, out)
