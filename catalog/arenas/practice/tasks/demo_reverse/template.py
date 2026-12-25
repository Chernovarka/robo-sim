ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        # Один оборот назад
        robot.stop()
