from machine import Pin, PWM


class Motor:
    def __init__(self, base):
        self.pwm = PWM(Pin(base), freq=1000, duty_u16=0)
        self.direction = Pin(base + 1, Pin.OUT)
        self.brake = Pin(base + 2, Pin.OUT)

    def power(self, percent):
        self.direction.value(percent < 0)
        self.brake.value(percent == 0)
        self.pwm.duty_u16(round(min(100, abs(percent)) * 65535 / 100))


left = Motor(2)
right = Motor(5)


def drive(a, b):
    left.power(a)
    right.power(b)


def stop():
    drive(0, 0)
