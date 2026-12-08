ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        # Запрещённый столбец
        robot.stop()
