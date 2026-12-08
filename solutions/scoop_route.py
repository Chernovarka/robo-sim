import math



class Delivery:
    def __init__(self):
        self.phase = "approach"
        self.since = 0

    def step(self, robot):
        now = robot.read("time")
        marker = robot.read("line.left") or robot.read("line.right")
        robot.stop()
        if self.phase == "approach":
            robot.servo(0)
            if marker:
                self.phase = "lift"
                self.since = now
            else:
                robot.drive(.06, -3 * robot.read("orientation.yaw"))
        elif self.phase == "lift":
            robot.servo(-.42)
            if now - self.since > .75:
                self.phase = "depart"
        elif self.phase in ("depart", "carry"):
            robot.drive(-.07, -3 * robot.read("orientation.yaw"))
            if not marker:
                self.phase = "carry"
            elif self.phase == "carry":
                robot.stop()
                self.phase = "lower"
                self.since = now
        elif self.phase == "lower":
            robot.servo(.16)
            if now - self.since > 1.4:
                self.phase = "retreat"
                self.since = now


class ScoopRoute:
    def __init__(self, count):
        self.remaining = count
        self.delivery = Delivery()
        self.phase = "deliver"
        self.marker_cleared = False
        self.entry_ticks = None

    def turn(self, robot, heading):
        error = heading - robot.read("orientation.yaw")
        error = math.atan2(math.sin(error), math.cos(error))
        if abs(error) < .014:
            return True
        robot.drive(0, max(-.85, min(.85, 2.5 * error)))
        return False

    def step(self, robot):
        robot.stop()
        now = robot.read("time")
        yaw = robot.read("orientation.yaw")
        marker = robot.read("line.left") or robot.read("line.right")
        ticks = (robot.read("encoder.left") + robot.read("encoder.right")) / 2
        if self.phase == "deliver":
            if self.entry_ticks is not None and abs(ticks - self.entry_ticks) < 680:
                robot.drive(.06, -3 * yaw)
                return
            self.entry_ticks = None
            if self.delivery.phase != "retreat":
                self.delivery.step(robot)
                return
            elapsed = now - self.delivery.since
            if self.remaining > 1 and elapsed > 1.8:
                robot.servo(-.42)
            if elapsed < (3.4 if self.remaining > 1 else 2.8):
                robot.drive(-.07, -3 * yaw)
                return
            self.remaining -= 1
            self.phase = "turn_north" if self.remaining else "done"
            if self.phase == "done":
                robot.servo(0)
        elif self.phase == "turn_north":
            if self.turn(robot, math.pi / 2):
                self.phase = "shift"
                self.marker_cleared = not marker
        elif self.phase == "shift":
            self.marker_cleared |= not marker
            if marker and self.marker_cleared:
                self.phase = "turn_east"
            else:
                robot.drive(.07, 3 * (math.pi / 2 - yaw))
        elif self.phase == "turn_east" and self.turn(robot, 0):
            self.phase = "prepare"
            self.prepare_until = now + .5
            robot.servo(0)
        elif self.phase == "prepare" and now >= self.prepare_until:
            self.delivery = Delivery()
            self.entry_ticks = ticks
            self.phase = "deliver"
