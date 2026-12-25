ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        print(robot.read("orientation.turn_rate"))
        if robot.read("orientation.yaw") < 1.53:
            robot.drive(0, 0.8)
        else:
            robot.stop()
