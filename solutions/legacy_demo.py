from robo_sim.training.interface import Command


class ExampleProgram:
    def __init__(self):
        self.phase = "approach"
        self.phase_time = 0.0

    def enter(self, phase, time_s):
        self.phase = phase
        self.phase_time = time_s

    def step(self, observation):
        elapsed = observation.time_s - self.phase_time
        distance = observation.infrared_m if observation.infrared_m is not None else observation.ultrasonic_m
        if self.phase == "approach":
            if distance is not None and distance <= 0.22:
                self.enter("raise", observation.time_s)
            else:
                if observation.line_left and not observation.line_right:
                    return Command(3, 4, 0, "Линия")
                if observation.line_right and not observation.line_left:
                    return Command(4, 3, 0, "Линия")
                return Command(4, 4, 0, "Поиск груза")
        if self.phase == "raise":
            if elapsed < 2 and observation.lift_m < 0.11:
                return Command(0, 0, 0.12, "Поднимаю груз")
            self.enter("reverse", observation.time_s)
        if self.phase == "reverse":
            if elapsed < 3:
                return Command(-3, -3, 0.12, "Везу груз")
            self.enter("turn", observation.time_s)
        if self.phase == "turn":
            if elapsed < 2:
                return Command(-2, 2, 0.12, "Поворот")
            self.enter("deliver", observation.time_s)
        if self.phase == "deliver":
            if elapsed < 3:
                return Command(3, 3, 0.12, "Доставка")
            self.enter("lower", observation.time_s)
        if self.phase == "lower":
            if elapsed < 2:
                return Command(0, 0, 0, "Опускаю груз")
            self.enter("done", observation.time_s)
        return Command(0, 0, 0, "Готово")


Program = ExampleProgram
