ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.finished = False

    def step(self, robot):
        robot.servo(-.32)
        self.finished |= robot.read("line.left") or robot.read("line.right")
        if self.finished:
            robot.stop()
        else:
            robot.drive(.045, -3 * robot.read("orientation.yaw"))
