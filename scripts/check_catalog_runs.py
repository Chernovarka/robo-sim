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
    total = 0
    with TemporaryDirectory() as directory:
        output = Path(directory) / "run.json"
        for task in catalog.list("tasks"):
            for robot_id in task["robots"]:
                for engine in catalog.get("robots", robot_id)["backends"]:
                    total += 1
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
                    contacts = result.get("boundary_contacts", {})
                    deep = {name: sample for name, sample in contacts.items() if sample["distance_m"] < -.0015}
                    passed = (grade["success"] and result["drive_model"] == "rigid"
                              and "floor" in contacts and not deep)
                    failures += int(not passed)
                    print(task["id"], robot_id, engine, result["drive_model"], grade["score"],
                          "OK" if passed else {"grade": grade, "contacts": contacts}, flush=True)
    print(f"Пройдено {total - failures} из {total}. Ошибок {failures}.")
    return int(failures > 0)


if __name__ == "__main__":
    sys.exit(main())
