import math
import time
from pathlib import Path
from xml.etree import ElementTree as ET

from shared import configure_bullet_view
from robo_sim.platform.planar import PlanarRobot
from robo_sim.training.interface import limited
from robo_sim.training.sensors import observe, sensor_mounts


TIME_STEP = 0.01
CONTROL_INTERVAL = 0.05


def run_planar(engine, gui, duration, output, program, world, camera_mode, save_result, make_record, root, playback=None):
    profile = world.robot_profile
    path = root / profile['urdf']
    mounts = sensor_mounts(path)
    start = world.task_profile['start']
    robot = PlanarRobot(profile, start['x'], start['y'], start.get('yaw_rad', 0.0))
    mechanism_name = 'servo_joint' if 'servo' in profile['actions'] else 'lift_joint'
    view = None
    viewer = None
    physics = None
    model = None
    data = None
    cargo_handles = {}
    status = 'complete'
    records = []
    if engine == 'pybullet':
        import pybullet as physics
        connection = physics.connect(physics.GUI if gui else physics.DIRECT)
        if connection < 0:
            raise RuntimeError('PyBullet connection failed')
        world.arena_scene.add_pybullet(physics)
        rotation = physics.getQuaternionFromEuler([0, 0, robot.yaw])
        view = physics.loadURDF(str(path), [robot.x, robot.y, profile['start_height_m']], rotation,
                                useFixedBase=True, flags=physics.URDF_USE_INERTIA_FROM_FILE)
        inertial_position, inertial_rotation = physics.getDynamicsInfo(view, -1)[3:5]
        joints = {physics.getJointInfo(view, index)[1].decode(): index
                  for index in range(physics.getNumJoints(view))}
        for item in world.cargo:
            color = ([.18, .68, .28, 1] if item.kind == "green" else
                     [.20, .43, .85, 1] if item.kind == "blue" else [.57, .58, .62, 1])
            half = [item.size / 2] * 3
            visual = physics.createVisualShape(physics.GEOM_BOX, halfExtents=half,
                                               rgbaColor=color)
            cargo_handles[item.id] = physics.createMultiBody(baseMass=0,
                baseVisualShapeIndex=visual, basePosition=[item.x, item.y, item.z])
        if gui:
            configure_bullet_view(physics)
            distance = 1.6 * max(world.arena_scene.size)
            physics.resetDebugVisualizerCamera(distance, 90, -78, [0, 0, 0])
    elif engine == 'mujoco':
        import mujoco
        from robo_sim.simulators.urdf_to_mjcf import make_world, mesh_assets_from_urdf
        scene = ET.fromstring(make_world(path, initial_height=profile['start_height_m']))
        world.arena_scene.add_mujoco(scene)
        body_node = scene.find('worldbody')
        for item in world.cargo:
            color = (".18 .68 .28 1" if item.kind == "green" else
                     ".20 .43 .85 1" if item.kind == "blue" else ".57 .58 .62 1")
            body = ET.SubElement(body_node, 'body', name=item.id, mocap='true',
                                 pos=f'{item.x} {item.y} {item.z}')
            ET.SubElement(body, 'geom', name=item.id + '_visible', type='box',
                          size=' '.join([str(item.size / 2)] * 3),
                          rgba=color, contype='0', conaffinity='0')
        model = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding='unicode'),
                                                assets=mesh_assets_from_urdf(path))
        data = mujoco.MjData(model)
        base_pos = model.jnt_qposadr[model.joint('base_freejoint').id]
        joints = {name: model.jnt_qposadr[model.joint(name).id]
                  for name in ('left_wheel_joint', 'right_wheel_joint', mechanism_name)}
        cargo_handles = {item.id: model.body_mocapid[model.body(item.id).id]
                         for item in world.cargo}
        if gui:
            from mujoco import viewer as mujoco_viewer
            viewer = mujoco_viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
            with viewer.lock():
                viewer.cam.distance = 1.6 * max(world.arena_scene.size)
                viewer.cam.azimuth = 90
                viewer.cam.elevation = -78
                viewer.cam.lookat[:] = [0, 0, .02]
    elif engine != 'planar':
        raise ValueError(f'Unknown engine {engine}')

    def show_robot():
        if engine == 'pybullet':
            base_pose = physics.multiplyTransforms([robot.x, robot.y, profile['start_height_m']],
                physics.getQuaternionFromEuler([0, 0, robot.yaw]), inertial_position, inertial_rotation)
            physics.resetBasePositionAndOrientation(view, *base_pose)
            for name, angle in (('left_wheel_joint', robot.left_angle),
                                ('right_wheel_joint', robot.right_angle),
                                (mechanism_name, robot.servo if mechanism_name == 'servo_joint' else robot.lift)):
                physics.resetJointState(view, joints[name], angle)
            for item in world.cargo:
                physics.resetBasePositionAndOrientation(cargo_handles[item.id],
                                                        [item.x, item.y, item.z], [0, 0, 0, 1])
            if gui and camera_mode in ('follow', 'grip'):
                if camera_mode == 'grip':
                    center = [robot.x + .16 * math.cos(robot.yaw), robot.y + .16 * math.sin(robot.yaw), .05]
                    physics.resetDebugVisualizerCamera(.55, math.degrees(robot.yaw) + 50, -42, center)
                else:
                    physics.resetDebugVisualizerCamera(1.0, 60, -50, [robot.x, robot.y, .03])
        elif engine == 'mujoco':
            data.qpos[base_pos:base_pos + 7] = [robot.x, robot.y, profile['start_height_m'],
                math.cos(robot.yaw / 2), 0, 0, math.sin(robot.yaw / 2)]
            data.qpos[joints['left_wheel_joint']] = robot.left_angle
            data.qpos[joints['right_wheel_joint']] = robot.right_angle
            data.qpos[joints[mechanism_name]] = (robot.servo if mechanism_name == 'servo_joint' else robot.lift)
            for item in world.cargo:
                data.mocap_pos[cargo_handles[item.id]] = [item.x, item.y, item.z]
            mujoco.mj_forward(model, data)
            if viewer is not None:
                if camera_mode in ('follow', 'grip'):
                    with viewer.lock():
                        if camera_mode == 'grip':
                            viewer.cam.lookat[:] = [robot.x + .16 * math.cos(robot.yaw),
                                                     robot.y + .16 * math.sin(robot.yaw), .05]
                            viewer.cam.distance = .55
                            viewer.cam.azimuth = math.degrees(robot.yaw) + 50
                            viewer.cam.elevation = -42
                        else:
                            viewer.cam.lookat[:] = [robot.x, robot.y, .03]
                            viewer.cam.distance = 1.0
                            viewer.cam.elevation = -50
                try:
                    viewer.sync()
                except RuntimeError:
                    if viewer.is_running():
                        raise

    command = None
    step_size = TIME_STEP if gui else CONTROL_INTERVAL
    steps_per_control = round(CONTROL_INTERVAL / step_size)
    steps = round(duration / step_size)
    try:
        for index in range(steps + 1):
            if engine == 'mujoco' and viewer is not None and not viewer.is_running():
                status = 'viewer_closed'
                break
            if engine == 'pybullet' and not physics.isConnected():
                status = 'viewer_closed'
                break
            if index % steps_per_control == 0:
                now = index * step_size
                observation = observe(now, robot.x, robot.y, robot.yaw, robot.yaw_rate,
                    robot.left_angle, robot.right_angle, robot.left_speed, robot.right_speed,
                    robot.lift, mounts, world, servo_rad=robot.servo)
                command = limited(program.step(observation))
                position = (robot.x, robot.y, profile['start_height_m'])
                records.append(make_record(now, observation, command, position, robot.yaw, world))
            if gui:
                if playback is not None and playback.frame_due(index, step_size):
                    show_robot()
                    playback.wait(index * step_size)
                elif playback is None and index % 2 == 0:
                    show_robot()
                    time.sleep(TIME_STEP * .35)
            if index < steps:
                robot.step(command, step_size, world)
        if status == "complete":
            show_robot()
    except KeyboardInterrupt:
        status = 'interrupted'
    finally:
        if viewer is not None:
            viewer.close()
        if physics is not None and physics.isConnected():
            physics.disconnect()
    save_result(engine, records, world, status, output)
