ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        robot.stop()
        t = robot.read("time")
        robot.leds(t < 1, 1 <= t < 2, t >= 2)
