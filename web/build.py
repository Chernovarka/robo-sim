import re
import json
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


catalog = Catalog()
catalog.validate()
out = root / "dist"
out.mkdir(exist_ok=True)
tasks = []
for task in catalog.list("tasks"):
    folder = catalog.task_path(task).parent
    variants = {}
    for robot in task["robots"]:
        _, _, settings = catalog.check(robot, task["arena"], task["id"])
        source = settings.get("reference_programs", {}).get(robot) or settings["example_program"]
        variants[robot] = dict(duration=settings["duration_s"], code=reference(root / source))
    tasks.append(dict(id=task["id"], name=task["name"], variants=variants,
                      path=str(folder.relative_to(root)), template=(folder / "template.py").read_text(),
                      description=(folder / "README.md").read_text().split("## Своя программа")[0].split("## Запуск")[0]))
(out / "tasks.json").write_text(json.dumps(tasks, ensure_ascii=False))
with ZipFile(out / "runtime.zip", "w", ZIP_DEFLATED) as archive:
    for pattern in ("src/robo_sim/**/*.py", "src/robo_sim/robots/**/*.urdf", "src/robo_sim/robots/**/*.stl",
                    "catalog/**/*.json", "catalog/equipment/*.xml", "solutions/*.py",
                    "scripts/robot_demo/train.py", "scripts/robot_demo/shared.py"):
        for path in root.glob(pattern):
            archive.write(path, path.relative_to(root))
    archive.write(root / "web/bridge.py", "mujoco.py")
for name in ("index.html", "app.js", "scene.js", "worker.js", "style.css"):
    shutil.copy(root / "web" / name, out)
