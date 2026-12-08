import math


class BoxReader:
    def __init__(self):
        self.bits = []
        self.on_marker = False
        self.pause_until = 0
        self.dock_heading = None
        self.dock_start_ticks = None
        self.parked = False

    def step(self, robot):
        robot.stop()
        if self.parked:
            return
        yaw = robot.read("orientation.yaw")
        now = robot.read("time")
        if self.dock_heading is None:
            marker = robot.read("line.left")
            if marker and not self.on_marker:
                self.bits.append("1" if robot.read("line.right") else "0")
                robot.display("READ " + "".join(self.bits))
                self.pause_until = now + .35
            self.on_marker = marker
            if now < self.pause_until:
                return
            if len(self.bits) < 10:
                robot.drive(.10, -3 * yaw)
                return
            answer = self.decode("".join(self.bits))
            robot.display(answer)
            odd = sum(int(digit) for digit in answer if digit.isdecimal()) % 2
            self.dock_heading = math.pi / 2 if odd else -math.pi / 2

        error = self.dock_heading - yaw
        ticks = (robot.read("encoder.left") + robot.read("encoder.right")) / 2
        if self.dock_start_ticks is None:
            if abs(error) > .02:
                robot.drive(0, max(-.95, min(.95, 2.5 * error)))
                return
            self.dock_start_ticks = ticks
        if abs(ticks - self.dock_start_ticks) > 220 and (robot.read("line.left") or robot.read("line.right")):
            self.parked = True
        else:
            robot.drive(.10, 3 * error)

    def decode(self, bits):
        return f"{self.answer(int(bits[:5], 2), int(bits[5:], 2)):05b}"
