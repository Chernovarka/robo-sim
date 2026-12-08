ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.phase = "raise"
        self.released_at = 0

    def step(self, robot):
        robot.stop()
        if self.phase == "raise":
            robot.lift(.09)
            if robot.read("lift.height") > .08:
                self.phase = "move"
        elif self.phase == "move":
            if robot.read("line.left") or robot.read("line.right"):
                self.phase = "lower"
            else:
                robot.drive(.075, -3 * robot.read("orientation.yaw"))
        elif self.phase == "lower":
            robot.lift(0)
            if robot.read("lift.height") < .008:
                self.released_at = robot.read("time")
                self.phase = "retreat"
        elif robot.read("time") - self.released_at < 3:
            robot.drive(-.09)
