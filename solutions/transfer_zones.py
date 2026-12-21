ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.leg = 0
        self.resume = 0
        self.turning = True

    def step(self, robot):
        robot.stop()
        now = robot.read("time")
        if self.leg == 2 or now < self.resume:
            return
        error = (.60, -.60)[self.leg] - robot.read("orientation.yaw")
        if self.turning:
            if abs(error) > .015:
                robot.drive(0, max(-1, min(1, 3 * error)))
                return
            self.turning = False
            self.ignore_until = now + 1.6
        if now >= self.ignore_until and (robot.read("line.left") or robot.read("line.right")):
            self.resume = now + 1.25
            self.leg += 1
            self.turning = True
        else:
            robot.drive(.15, 3 * error)
