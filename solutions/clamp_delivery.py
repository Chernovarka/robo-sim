ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.retreat_at = None

    def step(self, robot):
        robot.servo(.13)
        now = robot.read("time")
        if self.retreat_at is None and (robot.read("line.left") or robot.read("line.right")):
            self.retreat_at = now
        if self.retreat_at is None:
            robot.drive(.055, -3 * robot.read("orientation.yaw"))
        elif now - self.retreat_at < 2.5:
            robot.drive(-.07)
        else:
            robot.stop()
