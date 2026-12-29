from machine import Pin
from time import sleep_ms

lamps = [Pin(i, Pin.OUT) for i in (15, 16, 17)]
for active in lamps:
    for lamp in lamps:
        lamp.value(lamp == active)
    sleep_ms(1000)
