import math

from robo_sim.training.interface import Command


class PlacementProgram:
    def __init__(self):
        self.phase = "raise"
        self.phase_time = 0.0
        self.reverse_start = None
        self.line_ticks = None

    def enter(self, phase, observation):
        self.phase = phase
        self.phase_time = observation.time_s

    def step(self, observation):
        if self.phase == "raise":
            if observation.lift_m >= 0.105:
                self.enter("approach_line", observation)
            return Command(0, 0, 0.12, "Подъем груза")
        if self.phase == "approach_line":
            if observation.line_left or observation.line_right:
                self.line_ticks = (observation.left_encoder_ticks + observation.right_encoder_ticks) / 2
                self.enter("align_cargo", observation)
                return Command(-2.0, -2.0, 0.12, "Выравниваю груз")
            return Command(3.2, 3.2, 0.12, "Везу груз")
        if self.phase == "align_cargo":
            ticks = (observation.left_encoder_ticks + observation.right_encoder_ticks) / 2
            passed = (ticks - self.line_ticks) * (2 * math.pi * 0.05) / 360
            if passed <= -0.15:
                self.enter("brake", observation)
                return Command(0, 0, 0.12, "Останавливаюсь")
            return Command(-2.0, -2.0, 0.12, "Выравниваю груз")
        if self.phase == "brake":
            if observation.time_s - self.phase_time >= 0.6:
                self.enter("lower", observation)
            return Command(0, 0, 0.12, "Останавливаюсь")
        if self.phase == "lower":
            if observation.lift_m <= 0.012 and observation.time_s - self.phase_time >= 0.5:
                self.enter("settle", observation)
            return Command(0, 0, 0, "Опускаю груз")
        if self.phase == "settle":
            if observation.time_s - self.phase_time >= 0.4:
                self.reverse_start = (observation.left_encoder_ticks + observation.right_encoder_ticks) / 2
                self.enter("retreat", observation)
            return Command(0, 0, 0, "Освобождаю груз")
        if self.phase == "retreat":
            distance = observation.ultrasonic_m
            ticks = (observation.left_encoder_ticks + observation.right_encoder_ticks) / 2
            passed = abs(ticks - self.reverse_start) * (2 * math.pi * 0.05) / 360
            if (distance is not None and distance >= 0.38) or passed >= 0.80:
                self.enter("done", observation)
                return Command(0, 0, 0, "Готово")
            return Command(-3.0, -3.0, 0, "Отъезжаю")
        return Command(0, 0, 0, "Готово")


Program = PlacementProgram
