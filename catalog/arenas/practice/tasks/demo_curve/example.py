ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        print(robot.read("wheel.left_speed"), robot.read("wheel.right_speed"))
        if robot.read("orientation.yaw") < 1.54:
            robot.drive(0.14, 0.5)
        else:
            robot.stop()
