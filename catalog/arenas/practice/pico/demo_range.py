from machine import Pin, time_pulse_us
from time import sleep_ms, sleep_us
from wheels import drive, stop

trigger = Pin(18, Pin.OUT)
echo = Pin(19, Pin.IN)
while True:
    trigger.on()
    sleep_us(10)
    trigger.off()
    pulse = time_pulse_us(echo, 1, 30000)
    if pulse < 0 or pulse / 5800 <= 0.565:
        break
    drive(40, 40)
    sleep_ms(60)
stop()
