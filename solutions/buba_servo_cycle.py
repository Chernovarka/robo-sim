ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.phase = "approach"
        self.until = .6

    def step(self, robot):
        now = robot.read("time")
        line = robot.read("line.left") or robot.read("line.right")
        course = -3 * robot.read("orientation.yaw")
        robot.stop()
        if self.phase == "approach":
            robot.servo(-.5)
            if now < self.until:
                return
            if line and now > 5:
                self.phase = "lower"
            else:
                robot.drive(.105, course)
        elif self.phase == "lower":
            robot.servo(.12)
            if robot.read("servo.angle") > .10:
                self.phase = "depart"
        elif self.phase in ("depart", "pull"):
            if not line:
                self.phase = "pull"
            elif self.phase == "pull":
                self.phase = "release"
                self.until = now + .6
                return
            robot.drive(-.065, course)
        elif self.phase == "release":
            robot.servo(-.5)
            if self.until < now < self.until + 2.6:
                robot.drive(-.07, course)
