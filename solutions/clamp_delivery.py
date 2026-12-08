ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.phase = "approach"
        self.since = 0

    def step(self, robot):
        now = robot.read("time")
        marker = robot.read("line.left") or robot.read("line.right")
        robot.stop()
        if self.phase == "approach":
            if marker:
                self.phase = "close"
                self.since = now
            else:
                robot.drive(.06)
        elif self.phase == "close":
            robot.clamp(True)
            if now - self.since > .6:
                self.phase = "lift"
                self.since = now
        elif self.phase == "lift":
            robot.servo(-.35)
            if now - self.since > .7:
                self.phase = "depart"
        elif self.phase in ("depart", "carry"):
            robot.drive(.07, -3 * robot.read("orientation.yaw"))
            if not marker:
                self.phase = "carry"
            elif self.phase == "carry":
                robot.stop()
                self.phase = "lower"
                self.since = now
        elif self.phase == "lower":
            elapsed = now - self.since
            robot.servo(min(-.055, -.35 + .28 * elapsed))
            if elapsed > 1.2:
                robot.clamp(False)
                self.phase = "retreat"
                self.since = now
        elif self.phase == "retreat":
            if now - self.since < 2:
                robot.drive(-.07)
