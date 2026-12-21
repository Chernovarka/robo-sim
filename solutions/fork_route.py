import math


class ForkRoute:
    def __init__(self, count):
        self.remaining = count
        self.row = 0
        self.phase = "pickup"
        self.on_line = False
        self.turn_speed = 0

    def step(self, robot):
        robot.stop()
        yaw = robot.read("orientation.yaw")
        line = robot.read("line.left") or robot.read("line.right")
        hit = line and not self.on_line
        self.on_line = line
        height = robot.read("lift.height")
        if self.phase == "lift":
            robot.lift(.085)
            if height > .075:
                self.phase = "back"
            return
        if self.phase == "lower":
            robot.lift(0)
            if height < .005:
                self.phase = "leave"
                self.remaining -= 1
            return
        if self.phase == "done":
            return
        if self.phase == "shift":
            distance = robot.read("distance.front")
            if distance is None:
                return
            error = distance - (.823 - .5 * self.row)
            if abs(error) < .0006:
                self.row += 1
                self.phase = "east"
            else:
                robot.drive(max(-.09, min(.09, 3 * error)), 4 * (math.pi / 2 - yaw))
            return
        turns = {"west": (math.pi, "dock"), "north": (math.pi/2, "shift"), "east": (0, "pickup")}
        if self.phase in turns:
            target, following = turns[self.phase]
            error = math.atan2(math.sin(target - yaw), math.cos(target - yaw))
            if abs(error) < .003:
                self.phase = following
                self.turn_speed = 0
            else:
                self.turn_speed = min(.75, self.turn_speed + .045)
                robot.drive(0, max(-self.turn_speed, min(self.turn_speed, 4 * error)))
            return
        speed, heading, following = {
            "pickup": (.07, 0, "lift"), "back": (-.08, 0, "west"),
            "dock": (.07, math.pi, "lower"), "leave": (-.08, math.pi, "north" if self.remaining else "done"),
        }[self.phase]
        error = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
        if hit:
            self.phase = following
        else:
            robot.drive(speed, 4 * error)
