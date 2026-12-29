from machine import Pin
from time import ticks_ms, ticks_diff, sleep_ms
from wheels import drive, stop
from math import pi


class SpeedControl:
    def __init__(self, encoder_pin, radius):
        self.encoder = Pin(encoder_pin, Pin.IN)
        self.radius = radius
        self.distance = 2 * pi * radius / 360
        self.ticks = 0
        self.last = 0
        self.integral = 0
        self.encoder.irq(handler=self.pulse, trigger=Pin.IRQ_RISING)

    def pulse(self, pin):
        self.ticks += 1

    def power(self, target, dt):
        count = self.ticks
        speed = (count - self.last) * self.distance / dt
        self.last = count
        error = target - speed

        # Ограничиваем накопление ошибки при разгоне.
        self.integral = max(-0.2, min(0.2, self.integral + error * dt))
        correction = 80 * error + 180 * self.integral
        estimate = 6 + 94 * target / (self.radius * 11)
        return max(0, min(100, estimate + correction))


def run(radius):
    left = SpeedControl(8, radius)
    right = SpeedControl(10, radius)
    start = last = ticks_ms()
    drive(35, 35)

    while ticks_diff(ticks_ms(), start) < 2000:
        sleep_ms(50)
        now = ticks_ms()
        dt = ticks_diff(now, last) / 1000
        last = now
        drive(left.power(0.15, dt), right.power(0.15, dt))
    stop()
