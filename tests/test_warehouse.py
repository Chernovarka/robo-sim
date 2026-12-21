import math
import unittest
from pathlib import Path

from robo_sim.platform.api import ProgramAdapter
from robo_sim.platform.catalog import Catalog
from robo_sim.platform.grading import grade_warehouse, expected_final_leds
from robo_sim.platform.scene import ArenaScene
from robo_sim.platform.warehouse import WarehouseWorld
from robo_sim.training.sensors import observe, sensor_mounts


ROOT = Path(__file__).resolve().parents[1]


class WarehouseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = Catalog()
        cls.profile = cls.catalog.get('robots', 'buba')
        cls.mounts = sensor_mounts(ROOT / cls.profile['urdf'])

    def make_world(self, name, seed):
        task = self.catalog.get('tasks', name)
        scene = ArenaScene(self.catalog.get('arenas', name))
        return WarehouseWorld(task, scene, seed)

    def test_field_sizes_and_lines(self):
        for name in ('warehouse_sort', 'warehouse_height'):
            scene = ArenaScene(self.catalog.get('arenas', name))
            self.assertEqual(scene.size, [2.4, 1.5])
            self.assertEqual(len(scene.zones), 22)
            self.assertTrue(all(abs(line['width_m'] - 0.03) < 1e-9 for line in scene.lines.values()))
            self.assertEqual(len([key for key in scene.zones if key.startswith('control_')]), 10)
        self.assertTrue(any('points_m' in line for line in
                            ArenaScene(self.catalog.get('arenas', 'warehouse_height')).lines.values()))

    def test_jury_lottery_is_reproducible_and_not_hardcoded(self):
        for name, number_of_cubes, double_count, triple_count in (
                ('warehouse_sort', 10, 3, 0), ('warehouse_height', 11, 2, 1)):
            first = self.make_world(name, 17)
            second = self.make_world(name, 17)
            other = self.make_world(name, 19)
            self.assertEqual(first.initial, second.initial)
            self.assertNotEqual(first.initial, other.initial)
            self.assertEqual(len(first.cargo), number_of_cubes)
            self.assertEqual(list(first.initial.values()).count(1), 4)
            self.assertEqual(list(first.initial.values()).count(2), double_count)
            self.assertEqual(list(first.initial.values()).count(3), triple_count)

    def test_servo_scan_separates_empty_single_double_triple(self):
        world = self.make_world('warehouse_height', 42)
        for cell, height in world.initial.items():
            cx, cy = world.arena_scene.zones[f'cell_{cell}']['center_m']
            heading = math.pi / 2 if cy > 0 else -math.pi / 2
            origin_y = .37 if cy > 0 else -.37
            values = [world.scan_range(cx, origin_y, heading, angle)
                      for angle in (0.0, -.20, -.38)]
            self.assertEqual([value is not None for value in values],
                             [height >= level for level in range(1, 4)])

    def run_reference(self, name, grade):
        if not (ROOT / "solutions").is_dir():
            self.skipTest("Requires author solutions")
        from solutions.warehouse_reference import WarehouseReference

        world = self.make_world(name, 42)
        program = ProgramAdapter(WarehouseReference(grade), self.profile)
        x, y, yaw = -1.0, 0.0, 0.0
        left_angle = 0.0
        right_angle = 0.0
        servo_angle = 0.0
        interval = .05
        records = []
        for index in range(int(world.task_profile['duration_s'] / interval) + 1):
            current_time = index * interval
            observation = observe(current_time, x, y, yaw, 0.0, left_angle, right_angle,
                                  0.0, 0.0, 0.0, self.mounts, world, servo_rad=servo_angle)
            command = program.step(observation)
            records.append({'time_s': current_time,
                            'world': {'x': x, 'y': y, 'yaw_rad': yaw,
                                      'cargo': [item.as_dict() for item in world.cargo]},
                            'command': vars(command).copy(),
                            'observation': vars(observation).copy()})
            speed = .0314 * (command.left_wheel_rad_s + command.right_wheel_rad_s) / 2
            yaw_rate = .0314 * (command.right_wheel_rad_s - command.left_wheel_rad_s) / .172
            yaw = math.atan2(math.sin(yaw + yaw_rate * interval), math.cos(yaw + yaw_rate * interval))
            x += speed * math.cos(yaw) * interval
            y += speed * math.sin(yaw) * interval
            left_angle += command.left_wheel_rad_s * interval
            right_angle += command.right_wheel_rad_s * interval
            servo_angle = command.servo_rad
            for item in world.cargo:
                if item.level != 0 or world.initial[item.cell] != 1:
                    continue
                forward = (item.x - x) * math.cos(yaw) + (item.y - y) * math.sin(yaw)
                side = -(item.x - x) * math.sin(yaw) + (item.y - y) * math.cos(yaw)
                if .16 <= forward <= .24 and abs(side) < .025 and speed > .02:
                    item.x += speed * math.cos(yaw) * interval
                    item.y += speed * math.sin(yaw) * interval
        return world, records

    def test_reference_9_in_ideal_kinematics(self):
        world, records = self.run_reference('warehouse_sort', 9)
        result = grade_warehouse(world.task_profile, world.arena_scene, records,
                                 'complete', world, self.profile)
        self.assertEqual(result['score'], 29)
        self.assertTrue(result['success'])
        self.assertEqual(result['maximum_automatic'], 29)

    def test_visit_requires_the_zone_signal(self):
        world, records = self.run_reference('warehouse_sort', 9)
        for record in records:
            if record['time_s'] > 2:
                record['command']['leds'] = [False, False, False]
        result = grade_warehouse(world.task_profile, world.arena_scene, records,
                                 'complete', world, self.profile)
        self.assertEqual(result['checks']['control_visits'], [False] * 10)

    def test_reference_10_11_in_ideal_kinematics(self):
        world, records = self.run_reference('warehouse_height', 10)
        result = grade_warehouse(world.task_profile, world.arena_scene, records,
                                 'complete', world, self.profile)
        self.assertEqual(result['score'], 29)
        self.assertTrue(result['success'])
        self.assertEqual(result['maximum_automatic'], 29)

    def test_early_unloading_loses_the_cube_points(self):
        world, records = self.run_reference('warehouse_height', 10)
        singles = {item.id for item in world.cargo if world.initial[item.cell] == 1}
        cube = next(item for item in records[2]['world']['cargo'] if item['id'] in singles)
        cube['x'] += .01
        result = grade_warehouse(world.task_profile, world.arena_scene, records,
                                 'complete', world, self.profile)
        self.assertEqual(result['score'], 27)
        self.assertFalse(result['success'])

    def test_no_points_for_incorrect_final_signal(self):
        world, records = self.run_reference('warehouse_height', 10)
        records[-1]['command']['leds'] = (False, False, False)
        correct = expected_final_leds(world.task_profile, world.initial)
        if not any(correct):
            records[-1]['command']['leds'] = (True, True, True)
        result = grade_warehouse(world.task_profile, world.arena_scene, records,
                                 'complete', world, self.profile)
        self.assertEqual(result['score'], 24)
        self.assertFalse(result['checks']['final_indication'])

    def test_tower_displacement_loses_points(self):
        world, records = self.run_reference('warehouse_sort', 9)
        target = next(item for item in world.cargo if world.initial[item.cell] == 2)
        target.x += .2
        result = grade_warehouse(world.task_profile, world.arena_scene, records,
                                 'complete', world, self.profile)
        self.assertEqual(result['score'], 24)
        self.assertFalse(result['checks']['towers_untouched'])

    def test_warehouse_cli_has_seed_and_engine(self):
        import subprocess
        import sys
        command = [sys.executable, str(ROOT / 'scripts/platform.py'), 'run', '--task', 'warehouse_sort',
                   '--engine', 'mujoco', '--robot', 'buba', '--seed', '123', '--dry-run']
        response = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, check=True)
        self.assertIn('--seed 123', response.stdout)
        self.assertIn('warehouse_sort', response.stdout)


if __name__ == '__main__':
    unittest.main()
