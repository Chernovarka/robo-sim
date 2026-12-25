ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.count = 0
        self.previous = False

    def step(self, robot):
        line = robot.read("line.left") or robot.read("line.right")
        if line and not self.previous:
            self.count += 1
            robot.display(self.count)
        self.previous = line
        if robot.read("time") < 5:
            robot.drive(0.14)
        else:
            robot.stop()
