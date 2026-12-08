ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        time_s = robot.read("time")
        if time_s < 4.0:
            robot.drive(0.15)
            robot.servo(0.14)
        elif time_s < 8.0:
            robot.drive(0.0)
            robot.servo(-0.5)
        else:
            robot.stop()
            robot.servo(0.0)
        robot.display("BUBA")
