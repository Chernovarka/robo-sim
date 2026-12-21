import math

ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.phase = "approach"
        self.lines = 0
        self.on_line = False

    def step(self, robot):
        robot.stop()
        line = robot.read("line.left") or robot.read("line.right")
        if line and not self.on_line:
            self.lines += 1
        self.on_line = line
        height = robot.read("lift.height")
        yaw = robot.read("orientation.yaw")
        error = math.pi / 2 - yaw
        if self.phase == "approach":
            if self.lines == 2:
                self.phase = "pickup"
            else:
                robot.drive(.06, -3 * yaw)
        elif self.phase == "pickup":
            robot.lift(.09)
            if height > .08:
                self.phase = "depart"
        elif self.phase == "depart":
            if self.lines == 3:
                self.phase = "turn"
            else:
                robot.drive(-.06, -3 * yaw)
        elif self.phase == "turn":
            if abs(error) < .01:
                self.phase = "carry"
            else:
                robot.drive(0, min(.55, 2 * error))
        elif self.phase == "carry":
            if line:
                self.phase = "unload"
            else:
                robot.drive(.06, 3 * error)
        elif self.phase == "unload":
            robot.lift(0)
            if height < .008:
                self.leave_until = robot.read("time") + 3
                self.phase = "retreat"
        elif robot.read("time") < self.leave_until:
            robot.drive(-.09, 3 * error)
