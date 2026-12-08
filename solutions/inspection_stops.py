import math

ROBOSIM_API_VERSION = 1


class Program:
    headings = (0, math.pi / 2, 0)

    def __init__(self):
        self.station = 0
        self.depart_at = 0
        self.waiting = False
        self.turning = False
        self.depart_ticks = None

    def step(self, robot):
        now = robot.read("time")
        if self.station == len(self.headings):
            robot.stop()
            return
        if self.waiting:
            robot.stop()
            if now >= self.depart_at:
                self.station += 1
                self.waiting = False
                self.turning = True
            return

        heading = self.headings[self.station]
        offset = heading - robot.read("orientation.yaw")
        error = math.atan2(math.sin(offset), math.cos(offset))
        if self.turning and abs(error) > .025:
            robot.drive(0, max(-.9, min(.9, 2.4 * error)))
            return
        ticks = (robot.read("encoder.left") + robot.read("encoder.right")) / 2
        if self.turning:
            self.turning = False
            self.depart_ticks = ticks
        if self.depart_ticks is not None and abs(ticks - self.depart_ticks) < 350:
            robot.drive(.11, 3 * error)
            return
        if robot.read("line.left") or robot.read("line.right"):
            robot.stop()
            robot.display(f"Пост {self.station + 1}")
            self.waiting = True
            self.depart_at = now + 1.35
        else:
            robot.drive(.11, 3 * error)
