ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        # Через ворота в красную зону
        robot.stop()
