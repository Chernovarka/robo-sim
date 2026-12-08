import argparse
import json
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from robo_sim.platform.catalog import Catalog


def main():
    parser = argparse.ArgumentParser(description="Проверить авторские решения для всех роботов и заданий")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    if not (ROOT / "solutions").is_dir():
        parser.error("Для проверки нужна папка solutions/ с авторскими решениями")
    catalog = Catalog()
    catalog.validate()
    failures = 0
    with TemporaryDirectory() as directory:
        output = Path(directory) / "run.json"
        for task in catalog.list("tasks"):
            for robot_id in task["robots"]:
                for engine in catalog.get("robots", robot_id)["backends"]:
                    command = [sys.executable, str(ROOT / "scripts/platform.py"), "run",
                               "--task", task["id"], "--robot", robot_id, "--engine", engine,
                               "--seed", str(args.seed), "--output", str(output)]
                    run = subprocess.run(command, capture_output=True, text=True)
                    if run.returncode:
                        failures += 1
                        print(task["id"], robot_id, engine, run.stderr, flush=True)
                        continue
                    result = json.loads(output.read_text())
                    grade = result["grade"]
                    failures += int(not grade["success"])
                    print(task["id"], robot_id, engine, result["drive_model"], grade["score"],
                          "OK" if grade["success"] else grade.get("checks", grade), flush=True)
    return int(failures > 0)


if __name__ == "__main__":
    sys.exit(main())
