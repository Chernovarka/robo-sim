ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        # Разгрузите вилы на подставку
        robot.stop()
