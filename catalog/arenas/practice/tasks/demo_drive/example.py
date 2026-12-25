ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        if robot.read("time") < 2:
            robot.drive(0.15)
        else:
            robot.stop()
