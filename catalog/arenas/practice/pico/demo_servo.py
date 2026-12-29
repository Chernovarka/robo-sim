from machine import PWM, Pin
from time import sleep_ms

arm = PWM(Pin(14), freq=50)
arm.duty_ns(1500000)
sleep_ms(500)
# 1500 мкс + 600 мкс/рад × (−0,55 рад)
arm.duty_ns(1170000)
