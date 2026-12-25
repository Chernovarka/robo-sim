ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        robot.stop()
        distance = robot.read("distance.near")
        if distance is not None:
            robot.display(round(distance * 100))
