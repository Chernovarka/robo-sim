from machine import ADC, I2C, Pin

sensor = ADC(Pin(28))
bus = I2C(0)
raw = sensor.read_u16()
if raw:
    cm = round(raw * 100 / 65535)
    bus.writeto(0x3C, str(cm).encode())
