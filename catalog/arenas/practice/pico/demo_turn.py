from struct import unpack
from machine import I2C
from time import sleep_ms
from wheels import drive, stop

bus = I2C(0)


def angle():
    raw = bus.readfrom_mem(0x68, 0, 4)
    return unpack("<i", raw)[0] / 1000


while angle() < 1.53:
    power = min(45, 16 + 30 * (1.53 - angle()))
    drive(-power, power)
    sleep_ms(10)
stop()
