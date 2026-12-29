from machine import PWM, Pin
from time import sleep_ms

lift = PWM(Pin(14), freq=50)
lift.duty_ns(1000000)
sleep_ms(500)
# 1000 мкс + 1000 мкс × (10 см / 16 см)
lift.duty_ns(1625000)
