class Observation:
    def __init__(self, time_s, left_encoder_ticks, right_encoder_ticks,
                 left_wheel_rad_s, right_wheel_rad_s, ultrasonic_m, infrared_m,
                 line_left, line_right, yaw_rad, yaw_rate_rad_s, lift_m, servo_rad=0.0):
        self.time_s = time_s
        self.left_encoder_ticks = left_encoder_ticks
        self.right_encoder_ticks = right_encoder_ticks
        self.left_wheel_rad_s = left_wheel_rad_s
        self.right_wheel_rad_s = right_wheel_rad_s
        self.ultrasonic_m = ultrasonic_m
        self.infrared_m = infrared_m
        self.line_left = line_left
        self.line_right = line_right
        self.yaw_rad = yaw_rad
        self.yaw_rate_rad_s = yaw_rate_rad_s
        self.lift_m = lift_m
        self.servo_rad = servo_rad


class Command:
    def __init__(self, left_wheel_rad_s=0.0, right_wheel_rad_s=0.0,
                 lift_m=0.0, display_text="", servo_rad=0.0, leds=(False, False, False), clamp_closed=False):
        self.left_wheel_rad_s = left_wheel_rad_s
        self.right_wheel_rad_s = right_wheel_rad_s
        self.lift_m = lift_m
        self.servo_rad = servo_rad
        self.display_text = display_text
        self.leds = tuple(bool(value) for value in leds)
        self.clamp_closed = clamp_closed


def limited(command):
    return Command(
        left_wheel_rad_s=max(-10.0, min(10.0, float(command.left_wheel_rad_s))),
        right_wheel_rad_s=max(-10.0, min(10.0, float(command.right_wheel_rad_s))),
        lift_m=max(0.0, min(0.16, float(command.lift_m))),
        display_text=str(command.display_text)[:32],
        servo_rad=max(-1.0, min(1.0, float(command.servo_rad))),
        clamp_closed=bool(command.clamp_closed),
        leds=tuple(bool(value) for value in command.leds),
    )
