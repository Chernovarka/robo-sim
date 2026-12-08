from xml.etree import ElementTree as ET

from .world import TASK1_LINE_X, TASK1_START_X, TASK1_START_Y, TASK1_YELLOW_HALF


def label_segments():
    segments = {
        "top": (0, 0.045, 0.021, 0.004),
        "middle": (0, 0, 0.021, 0.004),
        "bottom": (0, -0.045, 0.021, 0.004),
        "upper_left": (-0.020, 0.022, 0.004, 0.024),
        "upper_right": (0.020, 0.022, 0.004, 0.024),
        "lower_left": (-0.020, -0.022, 0.004, 0.024),
        "lower_right": (0.020, -0.022, 0.004, 0.024),
    }
    digits = (
        ("5", {"top", "middle", "bottom", "upper_left", "lower_right"}),
        ("0", {"top", "bottom", "upper_left", "upper_right", "lower_left", "lower_right"}),
    )
    for digit_index, (digit, active) in enumerate(digits):
        for segment in sorted(active):
            dx, dy, half_x, half_y = segments[segment]
            yield f"label_{digit}_{digit_index}_{segment}", (
                TASK1_LINE_X + (digit_index - 0.5) * 0.065 + dx,
                -0.85 + dy,
                0.005,
            ), (half_x, half_y, 0.001)


def add_pybullet(p):
    def box(center, half, color):
        shape = p.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=color)
        return p.createMultiBody(baseMass=0, baseCollisionShapeIndex=-1,
                                 baseVisualShapeIndex=shape, basePosition=center)

    box([TASK1_START_X, TASK1_START_Y, 0.001], [TASK1_YELLOW_HALF, TASK1_YELLOW_HALF, 0.001],
        [0.98, 0.78, 0.22, 1])
    box([TASK1_LINE_X, 0, 0.003], [0.014, 0.80, 0.001], [0.10, 0.17, 0.22, 1])
    for number in range(10, 101, 10):
        x = TASK1_START_X + number * 0.02
        if number != 50:
            box([x, 0.89, 0.002], [0.004, 0.035 if number % 20 == 0 else 0.021, 0.001],
                [0.40, 0.44, 0.48, 1])
    box([-0.30, -0.92, 0.002], [1.45, 0.012, 0.001], [0.18, 0.19, 0.20, 1])
    for _, center, half in label_segments():
        box(center, half, [0.10, 0.17, 0.22, 1])


def add_mujoco(scene):
    worldbody = scene.find('worldbody')
    for name in ('blue_zone', 'green_zone', 'yellow_zone', 'center_line'):
        geom = worldbody.find(f"./geom[@name='{name}']")
        if geom is not None:
            worldbody.remove(geom)

    def box(name, x, y, size_x, size_y, color):
        ET.SubElement(worldbody, 'geom', name=name, type='box',
                      pos=f'{x} {y} 0.002', size=f'{size_x} {size_y} 0.001',
                      rgba=color, contype='0', conaffinity='0')

    box('start_yellow', TASK1_START_X, TASK1_START_Y, TASK1_YELLOW_HALF, TASK1_YELLOW_HALF,
        '0.98 0.78 0.22 1')
    box('line_50', TASK1_LINE_X, 0, 0.014, 0.80, '0.10 0.17 0.22 1')
    for number in range(10, 101, 10):
        if number != 50:
            box(f'ruler_{number}', TASK1_START_X + number * 0.02, 0.89,
                0.004, 0.035 if number % 20 == 0 else 0.021, '0.40 0.44 0.48 1')
    box('runway_edge', -0.30, -0.92, 1.45, 0.012, '0.18 0.19 0.20 1')
    for name, center, half in label_segments():
        ET.SubElement(worldbody, 'geom', name=name, type='box',
                      pos=f'{center[0]} {center[1]} {center[2]}',
                      size=f'{half[0]} {half[1]} {half[2]}',
                      rgba='0.10 0.17 0.22 1', contype='0', conaffinity='0')
