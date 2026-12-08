import math

from .world import CARGO_LENGTH, TASK1_LINE_X


def grade(world, position, time_s, status, speed_m_s=0.0):
    cargo = world.cargo[0]
    line_crossed = abs(cargo.x - TASK1_LINE_X) <= CARGO_LENGTH / 2 + 0.012
    released = world.held is None and cargo.id not in world.lowering
    robot_clear = math.hypot(float(position[0]) - cargo.x, float(position[1]) - cargo.y) >= 0.43
    stopped = bool(speed_m_s < 0.05)
    success = bool(status == "complete" and released and line_crossed and robot_clear and stopped and time_s <= 120)
    return {
        "task": "crate_placement",
        "success": success,
        "score": 1 if success else 0,
        "line50_crossed": bool(line_crossed),
        "cargo_released": bool(released),
        "robot_clear_of_cargo": bool(robot_clear),
        "robot_stopped": stopped,
        "distance_to_line_m": round(abs(cargo.x - TASK1_LINE_X), 4),
        "cargo_position": cargo.as_dict(),
    }
