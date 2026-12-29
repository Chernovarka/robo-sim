from machine import Pin, PWM
from time import sleep_ms

# GP2 и GP5 задают мощность. После паузы включаем тормоза.
left = PWM(Pin(2), freq=1000)
right = PWM(Pin(5), freq=1000)
brake_l = Pin(4, Pin.OUT, value=0)
brake_r = Pin(7, Pin.OUT, value=0)

power = 35000  # BUBA
left.duty_u16(power)
right.duty_u16(power)
sleep_ms(2000)
left.duty_u16(0)
right.duty_u16(0)
brake_l.on()
brake_r.on()
