ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        robot.stop()
        robot.servo(-0.55)
        angle = robot.read("servo.angle")
        robot.display(f"{angle:.2f} рад")
