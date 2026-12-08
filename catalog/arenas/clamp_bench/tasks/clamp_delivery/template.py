ROBOSIM_API_VERSION = 1


class Program:
    def step(self, robot):
        # Захват и доставка одного кубика
        robot.stop()
