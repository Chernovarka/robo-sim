ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        # Заезд в бокс задним ходом
        robot.stop()
