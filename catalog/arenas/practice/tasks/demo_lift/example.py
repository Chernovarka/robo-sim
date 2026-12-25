ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        robot.stop()
        robot.lift(0.10)
        height = robot.read("lift.height")
        robot.display(f"{height * 100:.1f} см")
