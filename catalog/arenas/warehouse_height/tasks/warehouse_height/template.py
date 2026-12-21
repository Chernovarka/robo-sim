ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        # Инвентаризация и разгрузка по памяти
        robot.stop()
