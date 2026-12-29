import argparse
import importlib.util
import json
import math
import os
import sys
import traceback
import time
from pathlib import Path

from shared import DT, ROBOT_HEIGHT, ROOT, URDF, Playback, configure_bullet_view

sys.path.insert(0, str(ROOT / "src"))
from robo_sim.training.placement import grade as grade_placement
from robo_sim.training.scene import add_pybullet as add_task1_pybullet, add_mujoco as add_task1_mujoco
from robo_sim.training.world import TASK1_START_X, TASK1_START_Y
from robo_sim.training.interface import limited
from robo_sim.training.sensors import observe, sensor_mounts
from robo_sim.training.world import CARGO_HEIGHT, TrainingWorld


CONTROL_INTERVAL = 0.05
DEFAULT_DURATION = 45.0
START_X = TASK1_START_X
START_Y = TASK1_START_Y


def load_program(path, task, robot_profile=None):
    if path is None:
        defaults = {"crate_placement": "legacy_placement.py", "demo": "legacy_demo.py"}
        if task not in defaults:
            raise ValueError(f"No program specified for task {task}")
        path = ROOT / "solutions" / defaults[task]
    module_path = Path(path).resolve()
    if module_path.is_relative_to(ROOT / "solutions") and str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    spec = importlib.util.spec_from_file_location("student_program", module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    student_program = module.Program()
    if getattr(module, "ROBOSIM_API_VERSION", None) == 1:
        from robo_sim.platform.api import ProgramAdapter
        from robo_sim.platform.catalog import Catalog
        profile = robot_profile or Catalog(ROOT / "catalog").get("robots", "boba")
        return ProgramAdapter(student_program, profile)
    return student_program


def make_record(time_s, observation, command, position, yaw, world, cargo_up_z=None):
    grip = getattr(world, "grip", {})
    if world.held in grip and not grip[world.held]["supported"]:
        world.held = None
        world.placements += 1
        world.last_event = "release"
    if world.held is None:
        for identifier, sample in grip.items():
            if sample["supported"] and sample["clearance_m"] >= sample["required_clearance_m"]:
                world.held = identifier
                world.pickups += 1
                world.last_event = "pickup"
                break
    return {
        "time_s": round(time_s, 3),
        "observation": vars(observation).copy(),
        "command": vars(command).copy(),
        "display": command.display_text,
        "world": {
            "x": round(float(position[0]), 5),
            "y": round(float(position[1]), 5),
            "yaw_rad": round(float(yaw), 5),
            "cargo": [cargo.as_dict() for cargo in world.cargo],
            **({"cargo_up_z": cargo_up_z} if cargo_up_z else {}),
            **({"grip": grip, **grip.get("cube", {})} if grip else {}),
            "held_cargo_id": world.held,
            "event": world.last_event,
        },
    }


def starting_pose(world):
    if hasattr(world, "task_profile"):
        start = world.task_profile["start"]
        return float(start["x"]), float(start["y"]), float(start.get("yaw_rad", 0))
    return START_X, START_Y, 0.0


def current_robot_height(world):
    if hasattr(world, "robot_profile"):
        return float(world.robot_profile.get("start_height_m", ROBOT_HEIGHT))
    return ROBOT_HEIGHT


def current_mechanism(world):
    if hasattr(world, "robot_profile") and "servo" in world.robot_profile["actions"]:
        return "servo_joint", "servo_motor"
    return "lift_joint", "lift_motor"


def servo_speed(world, default):
    actions = getattr(world, "robot_profile", {}).get("actions", {})
    return actions.get("servo", {}).get("max_speed_rad_s", default)


def current_urdf(world):
    if hasattr(world, "equipped_urdf"):
        return world.equipped_urdf
    if hasattr(world, "robot_profile"):
        return ROOT / world.robot_profile["urdf"]
    return URDF


def record_contact(world, boundary, distance, time_s):
    if not hasattr(world, "boundary_contacts"):
        world.boundary_contacts = {}
    previous = world.boundary_contacts.get(boundary)
    if previous is None or distance < previous["distance_m"]:
        world.boundary_contacts[boundary] = {"distance_m": distance, "time_s": time_s}


def save_result(engine, records, world, status, output):
    result = {
        "engine": engine,
        "task": world.task,
        "status": status,
        "duration_s": records[-1]["time_s"] if records else 0,
        "control_interval_s": DT if getattr(world, "pico", False) else CONTROL_INTERVAL,
        "record_interval_s": CONTROL_INTERVAL,
        "mode": "pico" if getattr(world, "pico", False) else "robosim",
        "robot_source": world.robot_profile["urdf"] if hasattr(world, "robot_profile") else str(URDF.relative_to(ROOT)),
        "drive_model": getattr(world, "drive_model", "rigid"),
        "cargo_state": world.summary(),
        "boundary_contacts": getattr(world, "boundary_contacts", {}),
        "display": records[-1]["display"] if records else "",
        "history": records,
    }
    if hasattr(world, "task_profile"):
        from robo_sim.platform.grading import grade_task
        if getattr(world, "warehouse", False):
            from robo_sim.platform.grading import grade_warehouse
            result["grade"] = grade_warehouse(world.task_profile, world.arena_scene, records,
                                              status, world, getattr(world, "robot_profile", None))
        else:
            result["grade"] = grade_task(world.task_profile, world.arena_scene, records, status,
                                         sensor_mounts(current_urdf(world)), getattr(world, "robot_profile", None))
    elif world.task == "crate_placement" and records:
        final_world = records[-1]["world"]
        previous = records[max(0, len(records) - 4)]
        elapsed = records[-1]["time_s"] - previous["time_s"]
        speed_m_s = (
            math.hypot(final_world["x"] - previous["world"]["x"],
                       final_world["y"] - previous["world"]["y"]) / elapsed
            if elapsed > 0 else 0.0
        )
        result["grade"] = grade_placement(
            world, (final_world["x"], final_world["y"]), records[-1]["time_s"],
            status, speed_m_s
        )
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2, default=json_scalar) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in result.items() if key != "history"}, ensure_ascii=False, indent=2, default=json_scalar))
    print(f"Saved: {output}")


def json_scalar(value):
    if hasattr(value, "item"):
        return value.item()
    raise TypeError(f"Cannot serialize {type(value).__name__}")


def cargo_color(cargo, world):
    if cargo.kind == "green":
        return (.18, .68, .31, 1)
    if cargo.kind == "blue":
        return (.19, .40, .84, 1)
    if cargo.kind == "hypothesis":
        return (.55, .55, .59, 1)
    if cargo.id == "base":
        return (.18, .42, .72, 1)
    if getattr(world, "warehouse", False) and cargo.level > 0:
        return (.21, .46, .72, 1)
    return (.95, .52, .16, 1)


def pybullet_cargo(p, world):
    objects = {}
    for cargo in world.cargo:
        color = cargo_color(cargo, world)
        is_warehouse = getattr(world, 'dynamic_cargo', False)
        half = [cargo.size / 2] * 3
        shape = p.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=color)
        collision = p.createCollisionShape(p.GEOM_BOX, halfExtents=half) if is_warehouse else -1
        objects[cargo.id] = p.createMultiBody(baseMass=.03 if is_warehouse else 0,
                                              baseCollisionShapeIndex=collision,
                                              baseVisualShapeIndex=shape, basePosition=[cargo.x, cargo.y, cargo.z])
        if cargo.sliding_friction is not None:
            p.changeDynamics(objects[cargo.id], -1, lateralFriction=cargo.sliding_friction)
    return objects


def grip_camera_target(position, yaw, previous):
    target = [position[0] + .22 * math.cos(yaw), position[1] + .22 * math.sin(yaw), .045]
    if previous is None:
        return target
    return [old + .08 * (new - old) for old, new in zip(previous, target)]


def overview_distance(scene):
    width, height = scene.size
    return max(.89 * width, 1.14 * height)


LED_POSITIONS = [(-.066, y, .002) for y in (.058, .044, .030)]


def led_color(enabled):
    return (1, .68, .04, 1) if enabled else (.09, .12, .14, 1)


def simulate(engine, gui, duration, output, program, world, camera_mode, playback):
    from contextlib import closing
    from robo_sim.pico import Board

    board = program if isinstance(program, Board) else None
    with closing(engine(gui, duration, output, board, world, camera_mode, playback)) as simulation:
        if board:
            board.run(simulation, DT)
            return
        observation = next(simulation, None)
        while observation is not None:
            command = limited(program.step(observation))
            try:
                observation = simulation.send(command)
            except StopIteration:
                break


def run_pybullet(gui, duration, output, board, world, camera_mode, playback):
    import pybullet as p
    from legacy_scene import make_world
    from robo_sim.simulators.pybullet_urdf import load_robot

    connection = p.connect(p.GUI if gui else p.DIRECT)
    if connection < 0:
        raise RuntimeError("PyBullet connection failed")
    robot_urdf = current_urdf(world)
    mounts = sensor_mounts(robot_urdf)
    start_x, start_y, start_yaw = starting_pose(world)
    camera_target = None
    records = []
    status = "complete"
    try:
        if gui:
            configure_bullet_view(p)
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(DT)
        p.setRealTimeSimulation(0)
        p.setPhysicsEngineParameter(numSolverIterations=80)
        if world.dynamic_cargo and not getattr(world, "warehouse", False):
            p.setPhysicsEngineParameter(numSubSteps=5)
        boundaries = {}
        if hasattr(world, "arena_scene"):
            objects = world.arena_scene.add_pybullet(p)
            boundaries = {body: name for name, body in objects.items()
                          if name == "floor" or name.startswith("wall_")}
        else:
            make_world(decorations=world.task != "crate_placement")
            if world.task == "crate_placement":
                add_task1_pybullet(p)
        start_rotation = p.getQuaternionFromEuler([0, 0, start_yaw])
        robot = load_robot(p, robot_urdf, [start_x, start_y, current_robot_height(world)], start_rotation)
        local_com = p.getDynamicsInfo(robot, -1)[3]
        names = {p.getJointInfo(robot, index)[1].decode(): index for index in range(p.getNumJoints(robot))}
        p.changeDynamics(robot, -1, lateralFriction=0.8)
        for name in ("left_wheel_joint", "right_wheel_joint"):
            p.changeDynamics(robot, names[name], lateralFriction=1.8)
            if board:
                p.setJointMotorControl2(robot, names[name], p.VELOCITY_CONTROL, force=0)
                p.changeDynamics(robot, names[name], jointDamping=board.drag)
        for index in range(p.getNumJoints(robot)):
            if p.getJointInfo(robot, index)[12].decode() in ("front_support", "rear_support") or "support" in p.getJointInfo(robot, index)[12].decode():
                p.changeDynamics(robot, index, lateralFriction=0.02)
        cargo_objects = pybullet_cargo(p, world)
        if "clamp_joint" in names:
            pad_links = {p.getJointInfo(robot, i)[12].decode(): i for i in range(p.getNumJoints(robot))}
        mechanism_joint, _ = current_mechanism(world)
        servo_rate = servo_speed(world, 2.5)
        scoop = getattr(world, "equipment", None) == "scoop_tray"
        forks = mechanism_joint == "lift_joint" and world.dynamic_cargo
        leds = []
        if gui and "leds" in getattr(world, "robot_profile", {}).get("actions", {}):
            for offset in LED_POSITIONS:
                shape = p.createVisualShape(p.GEOM_SPHERE, radius=.006, rgbaColor=led_color(False))
                leds.append(p.createMultiBody(baseMass=0, baseVisualShapeIndex=shape))
        if scoop:
            p.changeDynamics(robot, names[mechanism_joint], lateralFriction=.085)
        if gui:
            if hasattr(world, "arena_scene"):
                camera_distance = overview_distance(world.arena_scene)
                p.resetDebugVisualizerCamera(cameraDistance=camera_distance, cameraYaw=0,
                                             cameraPitch=-77, cameraTargetPosition=[0, 0, 0])
            else:
                p.resetDebugVisualizerCamera(cameraDistance=2.9, cameraYaw=65,
                                             cameraPitch=-52, cameraTargetPosition=[-1.0, 0, 0])
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
        control_steps = round(CONTROL_INTERVAL / DT)
        previous_yaw = start_yaw
        previous_t = 0.0
        for index in range(round(duration / DT) + 1):
            if not p.isConnected():
                status = "viewer_closed"
                break
            time_s = index * DT
            position, quaternion = p.getBasePositionAndOrientation(robot)
            yaw = p.getEulerFromQuaternion(quaternion)[2]
            if any(local_com):
                basis = p.getMatrixFromQuaternion(quaternion)
                position = tuple(position[i] - sum(basis[3*i+j] * local_com[j] for j in range(3))
                                 for i in range(3))
            mechanism_value = p.getJointState(robot, names[mechanism_joint])[0]
            lift_height = mechanism_value if mechanism_joint == "lift_joint" else 0.0
            if not getattr(world, "dynamic_cargo", False):
                world.update(position[0], position[1], yaw, lift_height, base_z=position[2], dt=DT)
            if getattr(world, 'dynamic_cargo', False):
                cargo_poses = {item.id: p.getBasePositionAndOrientation(cargo_objects[item.id])
                               for item in world.cargo}
                world.sync_cargo({name: pose[0] for name, pose in cargo_poses.items()})
            else:
                for cargo in world.cargo:
                    p.resetBasePositionAndOrientation(cargo_objects[cargo.id],
                                                      [cargo.x, cargo.y, cargo.z], [0, 0, 0, 1])
            if ("clamp_joint" in names or scoop or forks) and index % control_steps == 0:
                world.grip = {}
                for item in world.cargo:
                    if item.kind == "blue":
                        continue
                    cube = cargo_objects[item.id]
                    rotation = p.getMatrixFromQuaternion(p.getBasePositionAndOrientation(cube)[1])
                    links = [names[mechanism_joint]] if scoop or forks else [pad_links[name] for name in ("fixed_pad", "moving_pad")]
                    contacts = [any(contact[8] <= .0001 and (not (scoop or forks) or contact[7][2] < -.5)
                                    for contact in p.getContactPoints(robot, cube, linkIndexA=link))
                                for link in links]
                    world.grip[item.id] = {
                        "clearance_m": item.z - item.size / 2 * sum(abs(v) for v in rotation[6:9]),
                        "pad_contacts": contacts,
                        "supported": all(contacts),
                        "required_clearance_m": .058 if scoop or forks else .010,
                    }
            if leds and (playback is None or playback.frame_due(index, DT)):
                for lamp, offset in zip(leds, LED_POSITIONS):
                    center, orientation = p.multiplyTransforms(position, quaternion, offset, [0, 0, 0, 1])
                    p.resetBasePositionAndOrientation(lamp, center, orientation)
            if (gui and camera_mode in ("follow", "grip")
                    and (playback is None or playback.frame_due(index, DT))):
                if camera_mode == "grip":
                    camera_target = grip_camera_target(position, yaw, camera_target)
                    p.resetDebugVisualizerCamera(.46, math.degrees(start_yaw) + 45, -34 if scoop else -23, camera_target)
                else:
                    p.resetDebugVisualizerCamera(1.45, 55, -43, [position[0],position[1],.08])
            if board or index % control_steps == 0:
                if boundaries and index % control_steps == 0:
                    for contact in p.getContactPoints():
                        boundary = boundaries.get(contact[1]) or boundaries.get(contact[2])
                        if boundary:
                            record_contact(world, boundary, contact[8], time_s)
                left_angle, left_speed = p.getJointState(robot, names["left_wheel_joint"])[:2]
                right_angle, right_speed = p.getJointState(robot, names["right_wheel_joint"])[:2]
                elapsed = time_s - previous_t
                delta_yaw = math.atan2(math.sin(yaw - previous_yaw), math.cos(yaw - previous_yaw))
                yaw_rate = delta_yaw / elapsed if elapsed > 0 else 0
                previous_yaw, previous_t = yaw, time_s
                observation = observe(time_s, position[0], position[1], yaw, yaw_rate,
                                      left_angle, right_angle, left_speed, right_speed,
                                      lift_height, mounts, world,
                                      servo_rad=mechanism_value if mechanism_joint == "servo_joint" else 0.0)
                if board:
                    board.encoders(left_angle, right_angle)
                command = yield observation
                for lamp, enabled in zip(leds, command.leds):
                    p.changeVisualShape(lamp, -1, rgbaColor=led_color(enabled))
                cargo_up_z = ({name: p.getMatrixFromQuaternion(pose[1])[8]
                               for name, pose in cargo_poses.items()} if world.dynamic_cargo else None)
                if index % control_steps == 0:
                    records.append(make_record(time_s, observation, command, position, yaw, world, cargo_up_z))
            if index == round(duration / DT):
                break
            for joint, speed in (("left_wheel_joint", command.left_wheel_rad_s),
                                 ("right_wheel_joint", command.right_wheel_rad_s)):
                if board:
                    p.setJointMotorControl2(robot, names[joint], p.TORQUE_CONTROL,
                                            force=board.torque[joint])
                else:
                    p.setJointMotorControl2(robot, names[joint], p.VELOCITY_CONTROL,
                                            targetVelocity=speed, force=float(getattr(world, "robot_profile", {}).get("wheel_motor_max_force", 2.5)))
            if mechanism_joint == "lift_joint":
                p.setJointMotorControl2(robot, names[mechanism_joint], p.POSITION_CONTROL,
                                        targetPosition=command.lift_m, force=40.0, maxVelocity=0.14)
            else:
                p.setJointMotorControl2(robot, names[mechanism_joint], p.POSITION_CONTROL,
                                        targetPosition=command.servo_rad, force=1.5, maxVelocity=servo_rate)
            if "clamp_joint" in names:
                p.setJointMotorControl2(robot, names["clamp_joint"], p.POSITION_CONTROL,
                                        targetPosition=.034 if command.clamp_closed else 0, force=6, maxVelocity=.06)
            p.stepSimulation()
            if gui and playback is None:
                time.sleep(DT)
            elif gui and playback.frame_due(index, DT):
                playback.wait(time_s)
    finally:
        if p.isConnected():
            p.disconnect()
    save_result("pybullet", records, world, status, output)


def add_mujoco_cargo(xml, world):
    from xml.etree import ElementTree as ET

    worldbody = xml.find("worldbody")
    for cargo in world.cargo:
        color = " ".join(map(str, cargo_color(cargo, world)))
        dynamic = getattr(world, 'dynamic_cargo', False)
        body = ET.SubElement(worldbody, "body", name=cargo.id,
                             pos=f"{cargo.x} {cargo.y} {cargo.z}", **({} if dynamic else {'mocap': 'true'}))
        if dynamic:
            ET.SubElement(body, 'freejoint', name=f'{cargo.id}_free')
        geom = ET.SubElement(body, "geom", name=f"{cargo.id}_visual", type="box",
                      size=" ".join([str(cargo.size / 2)] * 3),
                      rgba=color, **({'mass': '0.03', 'solref': '0.006 1', 'friction': '0.8 0.004 0.0001'} if dynamic
                                    else {'contype': '0', 'conaffinity': '0'}))

        if dynamic and cargo.sliding_friction is not None:
            geom.set("solref", ".003 1")
            geom.set("solimp", ".94 .99 .001")
            geom.set("friction", f"{cargo.sliding_friction} .004 .0001")
            geom.set("priority", "1")


def run_mujoco(gui, duration, output, board, world, camera_mode, playback):
    import mujoco
    from xml.etree import ElementTree as ET
    from robo_sim.simulators.urdf_to_mjcf import make_world, mesh_assets_from_urdf

    robot_urdf = current_urdf(world)
    start_x, start_y, start_yaw = starting_pose(world)
    scene = ET.fromstring(make_world(robot_urdf, initial_height=current_robot_height(world)))
    if hasattr(world, "arena_scene"):
        world.arena_scene.add_mujoco(scene)
    elif world.task == "crate_placement":
        add_task1_mujoco(scene)
    add_mujoco_cargo(scene, world)
    scoop = getattr(world, "equipment", None) == "scoop_tray"
    if scoop:
        for index in (0, 1):
            surface = scene.find(f".//geom[@name='servo_arm_collision_{index}']")
            surface.set("friction", ".075 .004 .0001")
            surface.set("priority", "2")
            surface.set("solref", ".006 1")
        contact = ET.SubElement(scene, "contact")
        for item in world.cargo:
            if item.kind == "green":
                ET.SubElement(contact, "pair", geom1="arena_floor", geom2=item.id + "_visual",
                              solref=".003 1", solimp=".94 .99 .001", friction=".8 .8 .004 .0001 .0001")
    leds = []
    if gui and "leds" in getattr(world, "robot_profile", {}).get("actions", {}):
        base = scene.find(".//body[@name='base_link']")
        for i, offset in enumerate(LED_POSITIONS):
            name = f"led_{i}"
            ET.SubElement(base, "site", name=name, type="sphere", size=".006",
                          pos=" ".join(map(str, offset)), rgba=" ".join(map(str, led_color(False))))
            leds.append(name)
    if board:
        for motor in scene.findall("./actuator/velocity"):
            if motor.get("joint") in board.torque:
                joint = scene.find(f".//joint[@name='{motor.get('joint')}']")
                joint.set("damping", str(board.drag))
                motor.tag = "motor"
                del motor.attrib["kv"]
    model = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"),
                                            assets=mesh_assets_from_urdf(robot_urdf))
    model.vis.global_.fovy = 60
    substeps = 10 if scoop else 5
    model.opt.timestep = DT / substeps
    data = mujoco.MjData(model)
    start_index = model.jnt_qposadr[model.joint("base_freejoint").id]
    data.qpos[start_index:start_index + 7] = [start_x, start_y, current_robot_height(world),
                                               math.cos(start_yaw / 2), 0, 0, math.sin(start_yaw / 2)]
    mujoco.mj_forward(model, data)
    mechanism_joint, mechanism_motor = current_mechanism(world)
    contact_geoms = []
    forks = mechanism_joint == "lift_joint" and world.dynamic_cargo
    if forks:
        contact_geoms = [model.geom(f"lift_carriage_collision_{i}").id for i in range(2)]
    elif scoop:
        contact_geoms = [model.geom("servo_arm_collision_0").id]
    elif hasattr(world, "equipped_urdf"):
        contact_geoms = [model.geom(name + "_collision_0").id for name in ("fixed_pad", "moving_pad")]
    joint_names = ("left_wheel_joint", "right_wheel_joint", mechanism_joint)
    qpos = {name: model.jnt_qposadr[model.joint(name).id] for name in joint_names}
    qvel = {name: model.jnt_dofadr[model.joint(name).id] for name in joint_names}
    actuators = {name: model.actuator(name).id for name in ("left_wheel_motor", "right_wheel_motor", mechanism_motor)}
    mocap_ids = ({cargo.id: model.body_mocapid[model.body(cargo.id).id] for cargo in world.cargo}
                 if not getattr(world, 'dynamic_cargo', False) else {})
    cargo_body_ids = {cargo.id: model.body(cargo.id).id for cargo in world.cargo}
    base_id = model.body("base_link").id
    boundaries = {i: model.geom(i).name.removeprefix("arena_") for i in range(model.ngeom)
                  if model.geom(i).name.startswith("arena_wall_") or model.geom(i).name == "arena_floor"}
    mounts = sensor_mounts(robot_urdf)
    camera_target = None
    records = []
    status = "complete"
    rate = .14 if mechanism_joint == "lift_joint" else servo_speed(world, 2.0)
    mechanism_target = 0.0
    control_steps = round(CONTROL_INTERVAL / DT)
    previous_yaw = start_yaw
    previous_t = 0.0
    viewer = None
    previous_leds = None
    try:
        if gui:
            from mujoco import viewer as mujoco_viewer
            viewer = mujoco_viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
            with viewer.lock():
                if hasattr(world, "arena_scene"):
                    viewer.cam.distance = overview_distance(world.arena_scene)
                    viewer.cam.azimuth = 90
                    viewer.cam.elevation = -77
                    viewer.cam.lookat[:] = [0, 0, 0.02]
                else:
                    viewer.cam.distance = 2.9
                    viewer.cam.azimuth = 75
                    viewer.cam.elevation = -40
                    viewer.cam.lookat[:] = [-1.0, 0, 0.1]
        for index in range(round(duration / DT) + 1):
            if viewer is not None and not viewer.is_running():
                status = "viewer_closed"
                break
            time_s = index * DT
            position = data.xpos[base_id].copy()
            rotation = data.xmat[base_id].reshape(3, 3)
            yaw = math.atan2(rotation[1, 0], rotation[0, 0])
            mechanism_value = data.qpos[qpos[mechanism_joint]]
            lift_height = mechanism_value if mechanism_joint == "lift_joint" else 0.0
            if not getattr(world, "dynamic_cargo", False):
                world.update(position[0], position[1], yaw, lift_height, base_z=position[2], dt=DT)
            if getattr(world, 'dynamic_cargo', False):
                world.sync_cargo({item.id: data.xpos[cargo_body_ids[item.id]].copy()
                                  for item in world.cargo})
            else:
                for cargo in world.cargo:
                    data.mocap_pos[mocap_ids[cargo.id], :] = [cargo.x, cargo.y, cargo.z]
            if contact_geoms and index % control_steps == 0:
                world.grip = {}
                for item in world.cargo:
                    if item.kind == "blue":
                        continue
                    cube_id = model.geom(item.id + "_visual").id
                    touching = set()
                    for contact in data.contact:
                        if cube_id not in contact.geom or contact.dist > 0:
                            continue
                        first, second = contact.geom
                        normal_z = contact.frame[2] if second == cube_id else -contact.frame[2]
                        if not (scoop or forks) or normal_z > .5:
                            touching.add(first if second == cube_id else second)
                    contacts = [geom in touching for geom in contact_geoms]
                    world.grip[item.id] = {
                        "pad_contacts": contacts,
                        "supported": any(contacts) if scoop or forks else all(contacts),
                        "required_clearance_m": .058 if scoop or forks else .010,
                        "clearance_m": float(item.z - item.size / 2 * sum(abs(data.geom_xmat[cube_id, 6:9]))),
                    }
            if (viewer is not None and camera_mode in ("follow", "grip")
                    and (playback is None or playback.frame_due(index, DT))):
                with viewer.lock():
                    if camera_mode == "grip":
                        camera_target = grip_camera_target(position, yaw, camera_target)
                        viewer.cam.lookat[:] = camera_target
                        viewer.cam.distance = .46
                        viewer.cam.azimuth = math.degrees(start_yaw) + 135
                        viewer.cam.elevation = -34 if scoop else -23
                    else:
                        viewer.cam.lookat[:] = [position[0], position[1], .08]
                        viewer.cam.azimuth = 145
                        viewer.cam.distance = 1.45
                        viewer.cam.elevation = -43
            if board or index % control_steps == 0:
                if boundaries and index % control_steps == 0:
                    for contact in data.contact:
                        boundary = boundaries.get(contact.geom[0]) or boundaries.get(contact.geom[1])
                        if boundary:
                            record_contact(world, boundary, float(contact.dist), time_s)
                elapsed = time_s - previous_t
                delta_yaw = math.atan2(math.sin(yaw - previous_yaw), math.cos(yaw - previous_yaw))
                yaw_rate = delta_yaw / elapsed if elapsed > 0 else 0
                previous_yaw, previous_t = yaw, time_s
                observation = observe(time_s, position[0], position[1], yaw, yaw_rate,
                                      data.qpos[qpos["left_wheel_joint"]], data.qpos[qpos["right_wheel_joint"]],
                                      data.qvel[qvel["left_wheel_joint"]], data.qvel[qvel["right_wheel_joint"]],
                                      lift_height, mounts, world,
                                      servo_rad=mechanism_value if mechanism_joint == "servo_joint" else 0.0)
                if board:
                    board.encoders(data.qpos[qpos["left_wheel_joint"]], data.qpos[qpos["right_wheel_joint"]])
                command = yield observation
                cargo_up_z = ({name: float(data.xmat[body_id, 8])
                               for name, body_id in cargo_body_ids.items()} if world.dynamic_cargo else None)
                if index % control_steps == 0:
                    records.append(make_record(time_s, observation, command, position, yaw, world, cargo_up_z))
            if index == round(duration / DT):
                break
            data.ctrl[actuators["left_wheel_motor"]] = (board.torque["left_wheel_joint"] if board
                                                         else command.left_wheel_rad_s)
            data.ctrl[actuators["right_wheel_motor"]] = (board.torque["right_wheel_joint"] if board
                                                         else command.right_wheel_rad_s)
            target = command.lift_m if mechanism_joint == "lift_joint" else command.servo_rad
            mechanism_target += max(-rate * DT, min(rate * DT, target - mechanism_target))
            data.ctrl[actuators[mechanism_motor]] = mechanism_target
            if getattr(world, "equipment", None) == "side_clamp":
                data.ctrl[model.actuator("clamp_motor").id] = .034 if command.clamp_closed else 0
            mujoco.mj_step(model, data, nstep=substeps)
            if viewer is not None:
                if not viewer.is_running():
                    status = "viewer_closed"
                    break
                if playback is not None and not playback.frame_due(index, DT):
                    continue
                try:
                    changed = bool(leds) and previous_leds != command.leds
                    if changed:
                        with viewer.lock():
                            for name, enabled in zip(leds, command.leds):
                                model.site(name).rgba[:] = led_color(enabled)
                        previous_leds = command.leds
                    viewer.sync(state_only=playback is not None and not changed)
                except RuntimeError:
                    if viewer.is_running():
                        raise
                    status = "viewer_closed"
                    break
                if playback is None:
                    time.sleep(DT)
                else:
                    playback.wait(time_s)
    finally:
        if viewer is not None:
            viewer.close()
    save_result("mujoco", records, world, status, output)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--engine", choices=("pybullet", "mujoco", "planar"), required=True)
    parser.add_argument("--drive-model", choices=("planar", "rigid"), default="planar")
    parser.add_argument("--task", default="crate_placement")
    parser.add_argument("--scene-config", type=Path)
    parser.add_argument("--task-config", type=Path)
    parser.add_argument("--robot-config", type=Path)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--camera", choices=("overview", "follow", "grip"), default="overview")
    parser.add_argument("--duration", type=float, default=DEFAULT_DURATION)
    parser.add_argument("--speed", type=float)
    parser.add_argument("--program", type=Path)
    parser.add_argument("--pico", action="store_true")
    parser.add_argument("--cargo-file", type=Path)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.speed is not None and (not args.gui or not math.isfinite(args.speed) or args.speed <= 0):
        parser.error("--speed requires --gui and a finite positive speed")
    playback = Playback(args.speed) if args.speed is not None else None
    robot_profile = json.loads(args.robot_config.read_text(encoding="utf-8")) if args.robot_config else None
    if args.pico:
        if not (args.program and robot_profile and args.task_config and args.drive_model == "rigid"):
            parser.error("Pico requires a program and a rigid catalog task")
        from robo_sim.pico import Board
        program = Board(args.program, robot_profile)
    else:
        program = load_program(args.program, args.task, robot_profile)
    if args.scene_config or args.task_config:
        if not args.scene_config or not args.task_config or args.cargo_file:
            parser.error("Scene and task manifests must be provided together, without --cargo-file")
        from robo_sim.platform.scene import ArenaScene
        from robo_sim.platform.grading import validate_grading
        task_profile = json.loads(args.task_config.read_text(encoding="utf-8"))
        if robot_profile:
            from robo_sim.platform.catalog import robot_task
            task_profile = robot_task(task_profile, robot_profile["id"])
        arena_scene = ArenaScene.from_file(args.scene_config, task_profile)
        if "box_rule" in task_profile or "field_rule" in task_profile:
            from robo_sim.platform.box_code import box_arena
            manifest, answer = box_arena(arena_scene.manifest, task_profile, args.seed if args.seed is not None else 42)
            arena_scene = ArenaScene(manifest, task_profile)
            task_profile["expected_display"] = answer
        if task_profile["id"] != args.task or task_profile["arena"] != arena_scene.id:
            parser.error("Task and arena manifests do not match the selected task")
        if task_profile["runner"] == "warehouse_v1":
            from robo_sim.platform.warehouse import WarehouseWorld
            from robo_sim.platform.grading import validate_warehouse
            validate_warehouse(task_profile, arena_scene)
            seed = args.seed if args.seed is not None else task_profile['objects'].get('seed', 42)
            world = WarehouseWorld(task_profile, arena_scene, seed)
        else:
            validate_grading(task_profile, arena_scene)
            from robo_sim.training.world import Cargo
            cargo = [Cargo(item["id"], item["kind"], *item["center_m"], size=item["size_m"], sliding_friction=item.get("sliding_friction"))
                     for item in task_profile.get("cargo", [])]
            world = TrainingWorld(cargo=cargo, task=args.task)
            world.dynamic_cargo = bool(cargo)
            world.equipment = task_profile.get("equipment")
            if world.equipment:
                import tempfile
                from robo_sim.platform.equipment import attach_equipment, equipment_actions
                equipment_dir = tempfile.TemporaryDirectory()
                world.equipped_urdf = attach_equipment(ROOT / robot_profile["urdf"],
                    ROOT / "catalog/equipment" / f"{world.equipment}.xml", equipment_dir.name)
                robot_profile["actions"].update(equipment_actions(task_profile, robot_profile))
        world.arena_scene = arena_scene
        world.task_profile = task_profile
        if robot_profile is not None:
            world.robot_profile = robot_profile
    else:
        world = TrainingWorld.from_file(args.cargo_file) if args.cargo_file else TrainingWorld(task=args.task)
    output = args.output or ROOT / "data/training" / f"{args.task}_{args.engine}.json"
    if args.drive_model == "planar" and not hasattr(world, "robot_profile"):
        if args.engine == "planar":
            parser.error("The planar engine requires a catalog task and robot")
        args.drive_model = "rigid"
    world.pico = args.pico
    world.drive_model = "planar" if args.engine == "planar" else args.drive_model
    if args.drive_model == "planar" or args.engine == "planar":
        from planar_runner import run_planar
        if args.engine == "mujoco" and args.gui and sys.platform.startswith("linux"):
            exit_code = 0
            try:
                run_planar(args.engine, args.gui, args.duration, output, program, world, args.camera,
                           save_result, make_record, ROOT, playback)
            except BaseException:
                traceback.print_exc()
                exit_code = 1
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(exit_code)
        run_planar(args.engine, args.gui, args.duration, output, program, world, args.camera,
                   save_result, make_record, ROOT, playback)
    elif args.engine == "pybullet":
        simulate(run_pybullet, args.gui, args.duration, output, program, world, args.camera, playback)
    elif args.gui and sys.platform.startswith("linux"):
        exit_code = 0
        try:
            simulate(run_mujoco, args.gui, args.duration, output, program, world, args.camera, playback)
        except BaseException:
            traceback.print_exc()
            exit_code = 1
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(exit_code)
    else:
        simulate(run_mujoco, args.gui, args.duration, output, program, world, args.camera, playback)


if __name__ == "__main__":
    main()
