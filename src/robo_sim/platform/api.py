import math

from robo_sim.training.interface import Command


class Robot:
    def __init__(self, observation, profile, previous=None):
        self._observation = observation
        self._sensors = profile["sensors"]
        self._actions = profile["actions"]
        self._left = previous.left_wheel_rad_s if previous else 0.0
        self._right = previous.right_wheel_rad_s if previous else 0.0
        self._lift = previous.lift_m if previous else 0.0
        self._display = previous.display_text if previous else ""
        self._clamp = previous.clamp_closed if previous else False
        self._servo = previous.servo_rad if previous else 0.0
        self._leds = previous.leds if previous else (False, False, False)

    def read(self, sensor):
        if sensor not in self._sensors:
            raise ValueError(f"Sensor is not installed: {sensor}")
        return getattr(self._observation, self._sensors[sensor])

    def drive(self, speed_m_s, turn_rad_s=0.0):
        parameters = self._actions.get("drive")
        if parameters is None or parameters["kind"] != "differential":
            raise ValueError("Differential drive is not installed")
        radius = parameters["wheel_radius_m"]
        track = parameters["wheel_track_m"]
        maximum = parameters["max_wheel_rad_s"]
        if not radius or not track or not maximum:
            raise ValueError("Drive parameters are not configured")
        speed = float(speed_m_s)
        turn = float(turn_rad_s)
        if not math.isfinite(speed) or not math.isfinite(turn):
            raise ValueError("Drive command must be finite")
        left = (speed - turn * track / 2) / radius
        right = (speed + turn * track / 2) / radius
        ratio = max(1.0, abs(left) / maximum, abs(right) / maximum)
        self._left = left / ratio
        self._right = right / ratio

    def stop(self):
        self._left = 0.0
        self._right = 0.0

    def lift(self, height_m):
        parameters = self._actions.get("lift")
        if parameters is None:
            raise ValueError("Lift is not installed")
        height = float(height_m)
        if not math.isfinite(height):
            raise ValueError("Lift command must be finite")
        self._lift = max(parameters["min_m"], min(parameters["max_m"], height))

    def servo(self, angle_rad):
        parameters = self._actions.get("servo")
        if parameters is None or parameters["kind"] != "angle":
            raise ValueError("Servo is not installed")
        angle = float(angle_rad)
        if not math.isfinite(angle):
            raise ValueError("Servo command must be finite")
        self._servo = max(parameters["min_rad"], min(parameters["max_rad"], angle))

    def display(self, text):
        parameters = self._actions.get("display")
        if parameters is None:
            raise ValueError("Display is not installed")
        self._display = str(text)[:parameters["max_characters"]]

    def leds(self, first, second, third):
        if "leds" not in self._actions:
            raise ValueError("Three signal LEDs are not installed")
        self._leds = (bool(first), bool(second), bool(third))

    def clamp(self, closed):
        if "clamp" not in self._actions:
            raise ValueError("Clamp is not installed")
        self._clamp = bool(closed)

    def command(self):
        return Command(self._left, self._right, self._lift, self._display, self._servo, self._leds, self._clamp)


class ProgramAdapter:
    def __init__(self, student_program, robot_profile):
        self.student_program = student_program
        self.robot_profile = robot_profile
        self.last_command = None

    def step(self, observation):
        robot = Robot(observation, self.robot_profile, self.last_command)
        self.student_program.step(robot)
        self.last_command = robot.command()
        return self.last_command
