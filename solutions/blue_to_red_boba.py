import math

ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.phase = "approach"
        self.line_passed = False

    def step(self, robot):
        yaw = robot.read("orientation.yaw")
        distance = robot.read("distance.front")
        if robot.read("line.left") or robot.read("line.right"):
            self.line_passed = True

        if self.line_passed and distance is not None and distance <= 1.10:
            self.phase = "done"
            robot.stop()
        elif self.phase != "done":
            error = math.atan2(math.sin(-yaw), math.cos(-yaw))
            robot.drive(0.16, max(-0.6, min(0.6, 1.6 * error)))
        else:
            robot.stop()

        robot.display(self.phase)
