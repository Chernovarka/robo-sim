ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        distance = robot.read("distance.front")
        if distance is not None and distance > 0.55:
            robot.drive(0.12)
        else:
            robot.stop()
