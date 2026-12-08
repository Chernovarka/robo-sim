import math
from xml.etree import ElementTree as ET

from .interface import Observation
from .world import ARENA_HALF, LINE_HALF_WIDTH, TASK1_LINE_X


ENCODER_TICKS_PER_REVOLUTION = 360


def sensor_mounts(urdf_path):
    base = ET.parse(urdf_path).getroot().find("./link[@name='base_link']")
    names = {"ultrasonic_body", "infrared_sensor", "line_left", "line_right", "imu_board", "oled_display"}
    mounts = {}
    for visual in base.findall("visual"):
        if visual.get("name") in names:
            mounts[visual.get("name")] = tuple(float(value) for value in visual.find("origin").get("xyz").split())
    if names != set(mounts):
        raise ValueError(f"Missing sensor mounts: {names - set(mounts)}")
    return mounts


def transform_xy(x, y, yaw, point):
    local_x, local_y = point[:2]
    return (x + local_x * math.cos(yaw) - local_y * math.sin(yaw),
            y + local_x * math.sin(yaw) + local_y * math.cos(yaw))


def rectangle_distance(x, y, direction_x, direction_y, center_x, center_y, half_x, half_y):
    near = -math.inf
    far = math.inf
    for position, direction, lower, upper in (
        (x, direction_x, center_x - half_x, center_x + half_x),
        (y, direction_y, center_y - half_y, center_y + half_y),
    ):
        if abs(direction) < 1e-12:
            if position < lower or position > upper:
                return math.inf
            continue
        first = (lower - position) / direction
        second = (upper - position) / direction
        near = max(near, min(first, second))
        far = min(far, max(first, second))
    return max(0.0, near) if far >= max(0.0, near) else math.inf


def range_reading(x, y, yaw, mount, lower, upper, world):
    origin_x, origin_y = transform_xy(x, y, yaw, mount)
    direction_x, direction_y = math.cos(yaw), math.sin(yaw)
    if hasattr(world, "arena_scene"):
        areas = world.sensing_rectangles() + world.arena_scene.sensing_rectangles()
    else:
        areas = world.sensing_rectangles() + [
            (0, ARENA_HALF + 0.03, ARENA_HALF + 0.06, 0.03),
            (0, -ARENA_HALF - 0.03, ARENA_HALF + 0.06, 0.03),
            (ARENA_HALF + 0.03, 0, 0.03, ARENA_HALF + 0.06),
            (-ARENA_HALF - 0.03, 0, 0.03, ARENA_HALF + 0.06),
        ]
    nearest = min(rectangle_distance(origin_x, origin_y, direction_x, direction_y, *area) for area in areas)
    return round(nearest, 4) if lower <= nearest <= upper else None


def on_line(x, y, yaw, mount, world):
    sensor_x, sensor_y = transform_xy(x, y, yaw, mount)
    if hasattr(world, "arena_scene"):
        return bool(world.arena_scene.line_detected(x, y, yaw, mount))
    if world.task == "crate_placement":
        return bool(abs(sensor_x - TASK1_LINE_X) <= LINE_HALF_WIDTH and abs(sensor_y) <= 0.7)
    return bool(abs(sensor_y) <= LINE_HALF_WIDTH and abs(sensor_x) <= 2.7)


def observe(time_s, x, y, yaw, yaw_rate, left_angle, right_angle, left_speed, right_speed,
            lift_m, mounts, world, servo_rad=0.0):
    ticks = ENCODER_TICKS_PER_REVOLUTION / (2 * math.pi)
    return Observation(
        time_s=round(float(time_s), 4),
        left_encoder_ticks=int(round(float(left_angle) * ticks)),
        right_encoder_ticks=int(round(float(right_angle) * ticks)),
        left_wheel_rad_s=round(float(left_speed), 4),
        right_wheel_rad_s=round(float(right_speed), 4),
        ultrasonic_m=range_reading(x, y, yaw, mounts["ultrasonic_body"], 0.02, 4.0, world),
        infrared_m=(world.scan_range(x, y, yaw, servo_rad)
                    if getattr(world, "warehouse", False)
                    else range_reading(x, y, yaw, mounts["infrared_sensor"], 0.10, 0.80, world)),
        line_left=on_line(x, y, yaw, mounts["line_left"], world),
        line_right=on_line(x, y, yaw, mounts["line_right"], world),
        yaw_rad=round(float(yaw), 4),
        yaw_rate_rad_s=round(float(yaw_rate), 4),
        lift_m=round(float(lift_m), 4),
        servo_rad=round(float(servo_rad), 4),
    )
