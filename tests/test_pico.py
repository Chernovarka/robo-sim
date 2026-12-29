import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from robo_sim.pico import Board, PERIOD, motor_torque, peripherals, ticks_diff
from robo_sim.platform.catalog import Catalog
from robo_sim.training.interface import Observation


ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "catalog/arenas/practice/pico"


class PicoTests(unittest.TestCase):
    def setUp(self):
        self.catalog = Catalog()
        self.board = Board("main.py", self.catalog.get("robots", "boba"))
        self.board.observation = Observation(0, 0, 0, 0, 0, .35, .15, True, False, -.5, 0, .08)
        self.board.encoders(0, 0)
        self.board.update_inputs()
        self.board.next_step = 5000
        self.machine = peripherals(self.board)

    def test_motor_speed_load_brake_and_direction(self):
        motor = self.board.motor
        self.assertEqual(motor_torque(motor, .05, False, 0), 0)
        self.assertEqual(motor_torque(motor, 0, False, 4), 0)
        self.assertLess(motor_torque(motor, 0, True, 4), 0)
        self.assertEqual(motor_torque(motor, 1, False, motor["free_rad_s"]), 0)
        pwm = self.machine.PWM(2, duty_u16=65535)
        self.assertEqual(self.board.command().torque_nm[0], motor["stall_nm"])
        self.machine.Pin(3).on()
        self.assertEqual(self.board.command().torque_nm[0], -motor["stall_nm"])
        with self.assertRaises(ValueError):
            pwm.duty_u16(65536)
        pwm.deinit()
        self.assertEqual(self.board.command().pwm, [0, 0])

    def test_encoder_both_directions_and_skipped_edges(self):
        a = self.machine.Pin(8)
        b = self.machine.Pin(9)
        pulses = []
        a.irq(lambda pin: pulses.append(b.value()), a.IRQ_RISING)
        for angle in [math.tau, 0]:
            self.board.encoders(angle, 0)
            self.board.update_inputs()
        self.assertEqual(pulses, [0] * 360 + [1] * 360)

    def test_inputs_and_timing(self):
        self.assertEqual(ticks_diff(5, PERIOD - 3), 8)
        self.assertEqual(ticks_diff(PERIOD - 3, 5), -8)
        self.assertEqual(self.machine.ADC(26).read_u16(), 8000)
        self.assertEqual(self.machine.ADC(1).read_u16(), 56000)
        with self.assertRaises(ValueError):
            self.machine.ADC(12)
        with self.assertRaises(ValueError):
            self.machine.Pin(12).off()
        trigger, echo = self.machine.Pin(18), self.machine.Pin(19)
        self.assertEqual(self.machine.time_pulse_us(echo, 1, 50), -2)
        trigger.on()
        self.board.advance(10)
        trigger.off()
        self.assertEqual(self.machine.time_pulse_us(echo, 1, 30000), 2030)
        bus = self.machine.I2C(0)
        self.assertEqual(bus.readfrom_mem(0x68, 0, 4), (-500).to_bytes(4, "little", signed=True))
        self.assertEqual(bus.readfrom_mem(0x68, 2, 4), bytes([80, 0, 0, 0]))

    def test_modules_and_busy_loop_finish_and_unload(self):
        def simulate():
            for _ in range(4):
                yield self.board.observation

        original_time = sys.modules["time"]
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "lib").mkdir()
            (root / "lib/pico_drive.py").write_text("from machine import Pin\nPin(2).on()\nwhile True: pass\n")
            self.board.path = root / "main.py"
            self.board.path.write_text("import pico_drive\n")
            self.board.run(simulate(), .005)
        self.assertEqual(self.board.pins[2], 1)
        self.assertEqual(self.board.us, 20000)
        self.assertNotIn("pico_drive", sys.modules)
        self.assertIs(sys.modules["time"], original_time)

    def test_all_examples_on_rigid_engines(self):
        with tempfile.TemporaryDirectory() as folder:
            result = Path(folder) / "attempt.json"
            for task in self.catalog.list("tasks"):
                if "demo_order" not in task:
                    continue
                for robot in task["robots"]:
                    source = EXAMPLES / f"{task['id']}_{robot}.py"
                    programs = [source if source.exists() else EXAMPLES / f"{task['id']}.py"]
                    if task["id"] == "demo_drive":
                        programs.append(EXAMPLES / f"demo_drive_control_{robot}.py")
                    for program in programs:
                        for engine in ("mujoco", "pybullet"):
                            with self.subTest(program=program.name, robot=robot, engine=engine):
                                subprocess.run([sys.executable, "scripts/platform.py", "run",
                                                "--robot", robot, "--task", task["id"], "--engine", engine,
                                                "--pico", str(program), "--output", str(result)],
                                               cwd=ROOT, check=True, stdout=subprocess.DEVNULL, timeout=45)
                                data = json.loads(result.read_text())
                                self.assertEqual(data["mode"], "pico")
                                self.assertEqual(data["control_interval_s"], .005)
                                self.assertIn("torque_nm", data["history"][0]["command"])
                                self.assertTrue(data["grade"]["success"], data["grade"])
