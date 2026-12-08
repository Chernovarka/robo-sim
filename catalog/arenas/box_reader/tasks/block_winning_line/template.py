ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        # Блокировка выигрышного хода
        robot.stop()
