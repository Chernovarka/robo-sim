ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        left = robot.read("encoder.left")
        right = robot.read("encoder.right")
        if (left + right) / 2 > -360:
            robot.drive(-0.10)
        else:
            robot.stop()
