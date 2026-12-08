import math
import random

from robo_sim.training.world import Cargo, TrainingWorld


CUBE_SIZE = 0.04


def initial_layout(task, seed):
    objects = task['objects']
    counts = ([1] * objects['single'] + [2] * objects['double'] +
              [3] * objects['triple'])
    if len(counts) > 10:
        raise ValueError('More stacks than numbered cells')
    positions = list(range(10))
    random.Random(seed).shuffle(positions)
    return {index: counts[position] if position < len(counts) else 0
            for position, index in enumerate(positions)}


class WarehouseWorld(TrainingWorld):
    def __init__(self, task, scene, seed):
        self.task_profile = task
        self.arena_scene = scene
        self.warehouse = True
        self.dynamic_cargo = True
        self.seed = int(seed)
        self.initial = initial_layout(task, seed)
        cargo = []
        for cell, levels in self.initial.items():
            if not levels:
                continue
            x, y = scene.zones[f'cell_{cell}']['center_m']
            for layer in range(levels):
                item = Cargo(f'cube_{cell}_{layer}', 'cube', x, y, (layer + .5) * CUBE_SIZE, size=CUBE_SIZE)
                item.cell = cell
                item.level = layer
                cargo.append(item)
        super().__init__(cargo=cargo, task=task['id'])

    def update(self, *args, **kwargs):
        return None

    def planar_contact(self, x, y, yaw, movement_x, movement_y):
        forward_x, forward_y = math.cos(yaw), math.sin(yaw)
        advance = movement_x * forward_x + movement_y * forward_y
        if advance <= 0:
            return
        for item in self.cargo:
            forward = (item.x - x) * forward_x + (item.y - y) * forward_y
            lateral = -(item.x - x) * forward_y + (item.y - y) * forward_x
            if 0.11 <= forward <= 0.23 and abs(lateral) <= 0.057:
                if self.initial[item.cell] == 1:
                    nx, ny = item.x + movement_x, item.y + movement_y
                    if not self.arena_scene.blocks_rectangle(nx, ny, 0, [0, 0, item.size, item.size]):
                        item.x, item.y = nx, ny

    def summary(self):
        result = super().summary()
        result['seed'] = self.seed
        result['initial_layout'] = self.initial
        return result

    def scan_range(self, x, y, yaw, servo_rad, minimum=.1, maximum=.8):
        dx, dy = math.cos(yaw), math.sin(yaw)
        scan_x = x + .055 * dx
        scan_y = y + .055 * dy
        tilt = max(-.75, min(.75, float(servo_rad)))
        angle = -tilt
        nearest = math.inf
        for item in self.cargo:
            along = (item.x - scan_x) * dx + (item.y - scan_y) * dy - CUBE_SIZE / 2
            across = abs(-(item.x - scan_x) * dy + (item.y - scan_y) * dx)
            if not minimum <= along <= maximum or across > CUBE_SIZE / 2 + .009:
                continue
            beam_z = .025 + along * math.tan(angle)
            if item.z - CUBE_SIZE / 2 - .002 <= beam_z <= item.z + CUBE_SIZE / 2 + .002:
                nearest = min(nearest, along)
        return round(nearest, 4) if nearest < math.inf else None
