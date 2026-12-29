import argparse
import json
import shlex
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from robo_sim.platform.catalog import Catalog


def main():
    parser = argparse.ArgumentParser(description="RoboSim robot, arena, and task catalog")
    sub = parser.add_subparsers(dest="action", required=True)
    listing = sub.add_parser("list")
    listing.add_argument("kind", choices=("robots", "arenas", "tasks", "components"))
    describe = sub.add_parser("describe")
    describe.add_argument("kind", choices=("robots", "arenas", "tasks", "components"))
    describe.add_argument("id")
    sub.add_parser("validate")
    sub.add_parser("matrix")
    preview = sub.add_parser("preview")
    preview.add_argument("--task")
    preview.add_argument("--arena")
    preview.add_argument("--robot")
    preview.add_argument("--output", type=Path)
    preview.add_argument("--seed", type=int)
    check = sub.add_parser("check")
    check.add_argument("--robot", required=True)
    check.add_argument("--arena")
    check.add_argument("--task", "--scenario", required=True)
    run = sub.add_parser("run")
    run.add_argument("--robot", required=True)
    run.add_argument("--arena")
    run.add_argument("--task", "--scenario", required=True)
    run.add_argument("--engine", "--simulator", choices=("pybullet", "mujoco", "planar"), required=True)
    run.add_argument("--drive-model", choices=("planar", "rigid"))
    programs = run.add_mutually_exclusive_group()
    programs.add_argument("--program", type=Path)
    programs.add_argument("--pico", type=Path, help="Путь к main.py или папке проекта для виртуальной Pico")
    programs.add_argument("--template", action="store_true", help="Запустить template.py из папки задания")
    run.add_argument("--gui", action="store_true")
    run.add_argument("--duration", type=float)
    run.add_argument("--speed", type=float, help="Скорость воспроизведения в графическом окне")
    run.add_argument("--camera", choices=("overview", "follow", "grip"), default="overview")
    run.add_argument("--dry-run", action="store_true")
    run.add_argument("--output", type=Path)
    run.add_argument("--seed", type=int)
    args = parser.parse_args()
    catalog = Catalog()
    try:
        if args.action == "list":
            for item in catalog.list(args.kind):
                print(f"{item['id']:22s} {item['name']}")
        elif args.action == "describe":
            print(json.dumps(catalog.get(args.kind, args.id), ensure_ascii=False, indent=2))
        elif args.action == "validate":
            catalog.validate()
            print("Catalog is valid")
        elif args.action == "preview":
            from robo_sim.platform.scene import ArenaScene
            from robo_sim.platform.preview import save_arena_preview
            if not args.task and not args.arena:
                parser.error("Specify --task or --arena")
            task_profile = catalog.get("tasks", args.task) if args.task else None
            arena_id = args.arena or task_profile["arena"]
            if args.robot and task_profile:
                _, _, task_profile = catalog.check(args.robot, arena_id, args.task)
            arena_profile = catalog.get("arenas", arena_id)
            if task_profile and task_profile["arena"] != arena_id:
                parser.error("Task and arena do not match")
            if task_profile and ("box_rule" in task_profile or "field_rule" in task_profile):
                from robo_sim.platform.box_code import box_arena
                arena_profile, _ = box_arena(arena_profile, task_profile, args.seed if args.seed is not None else 42)
            scene = ArenaScene(arena_profile, task_profile)
            if task_profile and task_profile.get('runner') == 'warehouse_v1' and args.seed is not None:
                task_profile = {**task_profile, 'objects': {**task_profile['objects'], 'seed': args.seed}}
            filename = args.output or ROOT / "data/previews" / f"{arena_id}.svg"
            print(save_arena_preview(scene, filename, task_profile))
        elif args.action == "matrix":
            for task in catalog.list("tasks"):
                arena = catalog.get("arenas", task["arena"])
                for robot_id in task["robots"]:
                    robot = catalog.get("robots", robot_id)
                    engines = ",".join(robot.get("backends", [])) if catalog.runnable(robot, arena) else "not implemented"
                    mode = task.get("drive_model", "planar")
                    print(f"{task['id']:30s} {arena['id']:36s} {robot_id:10s} {engines} ({mode})")
        else:
            task_profile = catalog.get("tasks", args.task)
            arena_id = args.arena or task_profile["arena"]
            robot, arena, task = catalog.check(args.robot, arena_id, args.task)
            if args.action == "check":
                print(f"Compatible: {robot['name']} / {arena['name']} / {task['name']}")
                print(f"Executable now: {catalog.runnable(robot, arena)}")
            else:
                if not catalog.runnable(robot, arena):
                    raise ValueError("This robot/arena has no simulation backend yet")
                if args.engine != "planar" and args.engine not in robot["backends"]:
                    raise ValueError(f"Engine {args.engine} is not supported by {robot['id']}")
                command = [sys.executable, str(ROOT / "scripts/robot_demo/train.py"),
                           "--engine", args.engine, "--task", task["runner"] if arena["runner"] == "legacy_training_v6" else task["id"],
                           "--duration", str(args.duration if args.duration is not None else task["duration_s"]),
                           "--robot-config", str(ROOT / "catalog/robots" / f"{robot['id']}.json")]
                if arena.get("runner") == "scene_v1":
                    command += ["--scene-config", str(catalog.arena_path(arena["id"])),
                                "--task-config", str(catalog.task_path(task))]
                selected_program = args.program or task.get("reference_programs", {}).get(robot["id"]) or task.get("example_program")
                if args.template or (args.program is None and "demo_order" not in task and not (ROOT / "solutions").is_dir()):
                    selected_program = catalog.task_path(task).with_name("template.py")
                if args.pico:
                    command.append("--pico")
                    selected_program = args.pico / "main.py" if args.pico.is_dir() else args.pico
                if selected_program:
                    program_path = Path(selected_program)
                    if not program_path.is_absolute():
                        program_path = ROOT / program_path
                    if not program_path.is_file():
                        raise ValueError(f"Program file does not exist: {program_path}")
                    command += ["--program", str(program_path)]
                drive_model = args.drive_model or task.get("drive_model", "planar")
                if task.get("drive_model") == "rigid" and (args.engine == "planar" or drive_model != "rigid"):
                    parser.error("This task requires a rigid-body engine")
                command += ["--drive-model", drive_model]
                if args.gui:
                    command += ["--gui", "--camera", args.camera]
                if args.speed is not None:
                    command += ["--speed", str(args.speed)]
                if args.output:
                    command += ["--output", str(args.output.resolve())]
                if args.seed is not None:
                    command += ["--seed", str(args.seed)]
                if args.dry_run:
                    print(shlex.join(command))
                else:
                    subprocess.run(command, cwd=ROOT, check=True)
    except ValueError as error:
        parser.error(str(error))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
