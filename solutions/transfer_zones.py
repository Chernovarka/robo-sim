ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.finished = False

    def step(self, robot):
        if robot.read("line.left") or robot.read("line.right"):
            self.finished = True

        if self.finished:
            robot.stop()
            robot.display("Финиш")
        else:
            difference = robot.read("encoder.left") - robot.read("encoder.right")
            robot.drive(0.12, 0.002 * difference)
