from machine import ADC, I2C, Pin
from time import sleep_ms
from wheels import drive, stop

left = ADC(Pin(26))
right = ADC(Pin(27))
bus = I2C(0)
count = 0
previous = False
drive(45, 45)
while count < 2:
    black = min(left.read_u16(), right.read_u16()) < 32000
    if black and not previous:
        count += 1
        bus.writeto(0x3C, str(count).encode())
    previous = black
    sleep_ms(10)

# Проехать ещё немного, чтобы центр пересёк полосу.
sleep_ms(1100)
stop()
