from struct import unpack
from machine import I2C
from time import sleep_ms
from wheels import drive, stop

bus = I2C(0)
while True:
    raw = bus.readfrom_mem(0x68, 0, 4)
    yaw = unpack("<i", raw)[0] / 1000
    if yaw >= 1.52:
        break
    drive(23, 50)
    sleep_ms(10)
stop()
