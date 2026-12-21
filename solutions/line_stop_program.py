ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.line_found = False

    def step(self, robot):
        if robot.read("line.left") or robot.read("line.right"):
            self.line_found = True
        if self.line_found:
            robot.stop()
        else:
            robot.drive(0.13)
