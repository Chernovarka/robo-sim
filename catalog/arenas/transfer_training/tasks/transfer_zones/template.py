ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        # Объезд через розовую зону
        robot.stop()
