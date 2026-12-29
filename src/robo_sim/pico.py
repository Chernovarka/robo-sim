import ast
import math
import sys
from importlib.machinery import PathFinder, SourceFileLoader
from pathlib import Path
from types import ModuleType

from robo_sim.training.interface import Command


PERIOD = 1 << 30


class EndOfRun(BaseException):
    pass


def ticks_diff(a, b):
    return (a - b + PERIOD // 2) % PERIOD - PERIOD // 2


def motor_torque(parameters, duty, brake, speed, gain=1):
    stall = parameters["stall_nm"]
    dead = parameters["dead_zone"]
    voltage = math.copysign(max(0, abs(duty) - dead) / (1 - dead), duty)
    if not voltage and not brake:
        return 0.0
    effort = (0 if brake else voltage * gain) - speed / parameters["free_rad_s"]
    return stall * max(-1, min(1, effort))


class Board:
    def __init__(self, path, profile):
        self.path = Path(path).resolve()
        self.profile = profile
        self.motor = profile["pico_motor"]
        self.drag = self.motor["drag_nm_s"]
        self.torque = {"left_wheel_joint": 0, "right_wheel_joint": 0}
        self.pins = [0] * 30
        self.pwm = {}
        self.handlers = {}
        self.phase = [0, 0]
        self.polls = 0
        self.us = 0
        self.text = ""
        self.in_irq = False
        self.trigger = None
        self.echo = None

    def change(self, pin, state):
        state = int(bool(state))
        if self.pins[pin] == state:
            return
        self.pins[pin] = state
        if pin in self.handlers:
            obj, handler, edges = self.handlers[pin]
            if edges & (1 if state else 2):
                self.in_irq = True
                try:
                    handler(obj)
                finally:
                    self.in_irq = False

    def update_inputs(self):
        o = self.observation
        self.change(12, o.line_left)
        self.change(13, o.line_right)
        # Emit all intermediate quadrature edges, even at high wheel speeds.
        for i, target in enumerate(self.encoder_phase):
            pin = 8 + 2 * i
            direction = 1 if target > self.phase[i] else -1
            while self.phase[i] != target:
                self.phase[i] += direction
                phase = self.phase[i] % 4
                self.change(pin, phase in (1, 2))
                self.change(pin + 1, phase in (2, 3))

    def encoders(self, left, right):
        self.encoder_phase = [round(angle * 1440 / math.tau) for angle in (left, right)]

    def checkpoint(self):
        if self.in_irq:
            return
        self.polls += 1
        if self.polls >= 128:
            self.advance(self.step_us)

    def command(self):
        o = self.observation
        powers = []
        for i, (joint, speed) in enumerate(zip(self.torque, (o.left_wheel_rad_s, o.right_wheel_rad_s))):
            pin = 2 + i * 3
            brake = self.pins[pin + 2]
            duty = self.pwm[pin].duty / 65535 if pin in self.pwm else self.pins[pin]
            duty *= -1 if self.pins[pin + 1] else 1
            gain = self.motor["right_gain"] if i else 1
            self.torque[joint] = motor_torque(self.motor, duty, brake, speed, gain)
            powers.append(0 if brake else duty)
        actions = self.profile["actions"]
        lift = servo = 0
        if 14 in self.pwm and self.pwm[14].duty:
            pulse = self.pwm[14].pulse_us()
            if "lift" in actions:
                lift = min(1, max(0, (pulse - 1000) / 1000)) * actions["lift"]["max_m"]
            else:
                servo = min(actions["servo"]["max_rad"], max(actions["servo"]["min_rad"], (pulse - 1500) / 600))
        targets = [p * self.motor["free_rad_s"] for p in powers]
        cmd = Command(*targets, lift_m=lift, servo_rad=servo, display_text=self.text,
                      leds=self.pins[15:18] if "leds" in actions else (False,) * 3)
        cmd.pwm = powers
        cmd.torque_nm = list(self.torque.values())
        cmd.brake = list(map(bool, (self.pins[4], self.pins[7])))
        return cmd

    def advance(self, microseconds):
        if self.in_irq:
            if microseconds:
                raise RuntimeError("Нельзя ждать в обработчике прерывания")
            return
        if microseconds < 0 or not math.isfinite(microseconds):
            raise ValueError("Недопустимое время ожидания")
        if microseconds:
            self.polls = 0
        end = self.us + int(microseconds)
        while end >= self.next_step:
            self.us = self.next_step
            self.next_step += self.step_us
            try:
                self.observation = self.simulation.send(self.command())
            except StopIteration:
                raise EndOfRun from None
            self.update_inputs()
        self.us = end

    def read_clock(self):
        # Polling without sleep must also let the physics progress.
        now = self.us
        if not self.in_irq:
            self.advance(25)
        return now

    def clock(self):
        clock = ModuleType("time")
        clock.sleep = lambda s: self.advance(s * 1_000_000)
        clock.sleep_ms = lambda ms: self.advance(ms * 1000)
        clock.sleep_us = self.advance
        clock.ticks_us = lambda: self.read_clock() % PERIOD
        clock.ticks_ms = lambda: self.read_clock() // 1000 % PERIOD
        clock.ticks_diff = ticks_diff
        clock.ticks_add = lambda t, dt: (t + dt) % PERIOD
        clock.time = lambda: self.read_clock() // 1_000_000
        clock.monotonic = lambda: self.read_clock() / 1_000_000
        return clock

    def run(self, simulation, dt):
        self.simulation = simulation
        self.step_us = self.next_step = round(dt * 1_000_000)
        self.observation = next(simulation)
        self.update_inputs()
        machine = peripherals(self)
        clock = self.clock()
        modules = {"machine": machine, "time": clock, "utime": clock}
        saved = {k: sys.modules.get(k) for k in modules}
        sys.modules.update(modules)
        paths = sys.path[:]
        sys.path[:0] = [str(self.path.parent), str(self.path.parent / "lib")]
        project = ProjectImports(self.path.parent, self.checkpoint)
        sys.meta_path.insert(0, project)
        try:
            namespace = {"__name__": "__main__", "__file__": str(self.path),
                         "__pico_checkpoint__": self.checkpoint}
            exec(compile_program(self.path), namespace)
            # Outputs stay latched after main.py returns.
            while True:
                self.advance(self.step_us)
        except EndOfRun:
            pass
        finally:
            sys.path[:] = paths
            sys.meta_path.remove(project)
            for name in project.loaded:
                sys.modules.pop(name, None)
            for key, module in saved.items():
                if module is None:
                    sys.modules.pop(key, None)
                else:
                    sys.modules[key] = module


class ProjectImports:
    def __init__(self, root, checkpoint):
        self.root = root
        self.checkpoint = checkpoint
        self.loaded = set()

    def find_spec(self, fullname, path, target=None):
        spec = PathFinder.find_spec(fullname, path)
        if not spec or not isinstance(spec.loader, SourceFileLoader):
            return None
        if not Path(spec.origin).is_relative_to(self.root):
            return None
        spec.loader = self
        return spec

    def create_module(self, spec):
        return None

    def exec_module(self, module):
        self.loaded.add(module.__name__)
        module.__pico_checkpoint__ = self.checkpoint
        exec(compile_program(Path(module.__file__)), vars(module))


def compile_program(path):
    class PollLoops(ast.NodeTransformer):
        def visit_While(self, node):
            self.generic_visit(node)
            call = ast.Expr(ast.Call(ast.Name("__pico_checkpoint__", ast.Load()), [], []))
            node.body.insert(0, ast.copy_location(call, node))
            return node

    tree = ast.parse(path.read_bytes(), filename=str(path))
    tree = ast.fix_missing_locations(PollLoops().visit(tree))
    return compile(tree, str(path), "exec")


def peripherals(board):
    class Pin:
        IN, OUT, OPEN_DRAIN = 0, 1, 2
        PULL_UP, PULL_DOWN = 1, 2
        IRQ_RISING, IRQ_FALLING = 1, 2

        def __init__(self, id, mode=None, pull=None, *, value=None):
            self.id = id.id if isinstance(id, Pin) else id
            if type(self.id) is not int or self.id not in range(30):
                raise ValueError(f"Нет вывода GP{self.id}")
            self.init(mode, pull, value=value)

        def init(self, mode=None, pull=None, *, value=None):
            if mode is not None:
                if mode not in (self.IN, self.OUT, self.OPEN_DRAIN):
                    raise ValueError("Неизвестный режим вывода")
                self.mode = mode
            if pull is not None and self.id in (0, 1, 22):
                board.change(self.id, pull == self.PULL_UP)
            if value is not None:
                self.value(value)

        def value(self, state=None):
            if state is None:
                board.read_clock()
                if self.id == 19 and board.echo:
                    return int(board.echo[0] <= board.us < board.echo[1])
                return board.pins[self.id]
            if self.id in (8, 9, 10, 11, 12, 13, 19, 26, 27, 28):
                raise ValueError(f"GP{self.id} подключён к датчику")
            if self.id == 18:
                if state:
                    board.trigger = board.us
                elif board.trigger is not None:
                    distance = board.observation.ultrasonic_m
                    board.echo = None
                    if distance is not None and board.us - board.trigger >= 10:
                        start = board.us + 100
                        board.echo = start, start + round(distance * 5800)
                    board.trigger = None
            board.change(self.id, state)

        __call__ = value

        def on(self):
            self.value(1)

        def off(self):
            self.value(0)

        high, low = on, off

        def irq(self, handler=None, trigger=3):
            if handler is None:
                board.handlers.pop(self.id, None)
            else:
                board.handlers[self.id] = self, handler, trigger

    class PWM:
        def __init__(self, pin, **options):
            self.id = Pin(pin).id
            self.hz, self.duty = 1000, 0
            self.init(**options)

        def init(self, *, freq=None, duty_u16=None, duty_ns=None):
            if duty_u16 is not None and duty_ns is not None:
                raise ValueError("Выберите один способ задания импульса")
            self.freq(freq)
            self.duty_u16(duty_u16)
            self.duty_ns(duty_ns)
            board.pwm[self.id] = self

        def freq(self, hz=None):
            if hz is None:
                return self.hz
            if type(hz) is not int or hz <= 0:
                raise ValueError("Частота должна быть положительным целым числом")
            self.hz = hz

        def duty_u16(self, duty=None):
            if duty is None:
                return self.duty
            if type(duty) is not int or not 0 <= duty <= 65535:
                raise ValueError("Ожидается целое число от 0 до 65535")
            self.duty = duty

        def pulse_us(self):
            return 1_000_000 * self.duty / (65535 * self.hz)

        def duty_ns(self, ns=None):
            if ns is None:
                return round(self.pulse_us() * 1000)
            self.duty_u16(round(ns * self.hz * 65535 / 1_000_000_000))

        def deinit(self):
            board.pwm.pop(self.id, None)
            board.change(self.id, 0)

    class ADC:
        def __init__(self, pin):
            self.id = Pin(pin).id
            if self.id in range(3):
                self.id += 26
            if self.id not in (26, 27, 28):
                raise ValueError("Доступны GP26, GP27 и GP28")

        def read_u16(self):
            board.read_clock()
            o = board.observation
            if self.id == 28:
                return min(65535, round(o.infrared_m * 65535)) if o.infrared_m is not None else 0
            return 8000 if (o.line_left if self.id == 26 else o.line_right) else 56000

    def time_pulse_us(pin, level, timeout_us=1_000_000):
        if pin.id != 19 or level != 1:
            raise ValueError("Ожидается высокий импульс на GP19")
        if not board.echo or board.us >= board.echo[1] or board.echo[0] - board.us > timeout_us:
            board.advance(timeout_us)
            return -2
        start, end = board.echo
        start = max(start, board.us)
        board.advance(start - board.us + min(end - start, timeout_us))
        return end - start if end - start <= timeout_us else -1

    class I2C:
        def __init__(self, id, *, scl=None, sda=None, freq=400000):
            if id != 0 or (scl and scl.id != 21) or (sda and sda.id != 20):
                raise ValueError("Учебная шина I2C(0) использует GP20 и GP21")

        def scan(self):
            board.read_clock()
            return [0x3c, 0x68]

        def readfrom_mem(self, addr, reg, nbytes):
            board.read_clock()
            o = board.observation
            values = [o.yaw_rad, o.yaw_rate_rad_s, o.lift_m if "lift" in board.profile["actions"] else o.servo_rad,
                      o.left_wheel_rad_s, o.right_wheel_rad_s]
            if addr != 0x68 or reg not in range(5) or nbytes != 4:
                raise OSError("Неизвестный регистр учебного модуля")
            return round(values[reg] * 1000).to_bytes(4, "little", signed=True)

        def writeto(self, addr, data):
            if addr != 0x3c:
                raise OSError("Нет такого устройства")
            board.text = bytes(data).decode("utf-8")[:32]
            return len(data)

    module = ModuleType("machine")
    module.Pin, module.PWM, module.ADC, module.I2C = Pin, PWM, ADC, I2C
    module.time_pulse_us = time_pulse_us
    return module
