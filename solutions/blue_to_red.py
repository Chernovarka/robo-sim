import math

ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.phase = "approach"
        self.on_line = False
        self.lines = 0

    def step(self, robot):
        robot.stop()
        yaw = robot.read("orientation.yaw")
        error = -math.pi / 2 - yaw
        line = robot.read("line.left") or robot.read("line.right")
        if line and not self.on_line:
            self.lines += 1
        self.on_line = line
        if self.phase == "approach":
            if self.lines == 2:
                self.phase = "turn"
            else:
                robot.drive(.14, -3 * yaw)
        elif self.phase == "turn":
            if abs(error) < .015:
                self.phase = "clear"
            else:
                robot.drive(0, max(-.85, 2.5 * error))
        elif self.phase in ("clear", "reverse"):
            if not line:
                self.phase = "reverse"
            elif self.phase == "reverse":
                self.phase = "done"
                return
            robot.drive(-.10, 3 * error)
