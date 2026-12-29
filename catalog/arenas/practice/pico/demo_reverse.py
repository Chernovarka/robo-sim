from machine import Pin
from time import sleep_ms
from wheels import drive, stop

count = [0, 0]


def tick(pin):
    if pin == left:
        count[0] += 1
    else:
        count[1] += 1


left = Pin(8, Pin.IN)
right = Pin(10, Pin.IN)
left.irq(tick, Pin.IRQ_RISING)
right.irq(tick, Pin.IRQ_RISING)

drive(-32, -32)
while min(count) < 350:
    sleep_ms(5)
stop()
print(count)
