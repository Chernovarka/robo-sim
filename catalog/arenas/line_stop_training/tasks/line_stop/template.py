ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        # Остановка у чёрной полосы
        robot.stop()
