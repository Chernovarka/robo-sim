import math

ROBOSIM_API_VERSION = 1


class Program:
    def __init__(self):
        self.phase = "approach"

    def drive_heading(self, robot, speed, target_yaw):
        yaw = robot.read("orientation.yaw")
        difference = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))
        correction = max(-0.6, min(0.6, 1.6 * difference))
        robot.drive(speed, correction)

    def step(self, robot):
        distance = robot.read("distance.front")
        on_line = robot.read("line.left") or robot.read("line.right")
        yaw = robot.read("orientation.yaw")

        if self.phase == "approach":
            self.drive_heading(robot, 0.16, 0.0)
            if on_line:
                self.phase = "beyond"

        elif self.phase == "beyond":
            if distance is not None and distance <= 1.40:
                self.phase = "turn"
                robot.stop()
            else:
                self.drive_heading(robot, 0.16, 0.0)

        elif self.phase == "turn":
            difference = math.atan2(math.sin(math.pi - yaw), math.cos(math.pi - yaw))
            if abs(difference) <= 0.08:
                self.phase = "return"
                robot.stop()
            else:
                robot.drive(0.0, max(-0.8, min(0.8, 1.6 * difference)))

        elif self.phase == "return":
            if distance is not None and distance <= 1.10:
                self.phase = "done"
                robot.stop()
            else:
                self.drive_heading(robot, 0.16, math.pi)

        else:
            robot.stop()

        robot.display(self.phase)
