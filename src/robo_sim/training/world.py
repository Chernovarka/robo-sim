import json
import math
from pathlib import Path


ARENA_HALF = 3.0
LINE_HALF_WIDTH = 0.035
CARGO_LENGTH = 0.10
CARGO_WIDTH = 0.10
CARGO_HEIGHT = 0.10
TASK1_LINE_X = -0.60
TASK1_START_X = -1.60
TASK1_START_Y = 0.0
TASK1_YELLOW_HALF = 0.48
FORK_CARGO_X = 0.294
FORK_TOP_Z = 0.017
FORK_JOINT_Z = -0.095


class Cargo:
    def __init__(self, cargo_id, kind, x, y, z=None, size=CARGO_HEIGHT, sliding_friction=None):
        self.id = cargo_id
        self.kind = kind
        self.x = float(x)
        self.y = float(y)
        self.size = size
        self.sliding_friction = sliding_friction
        self.z = size / 2 if z is None else float(z)

    def as_dict(self):
        return {
            "id": self.id,
            "kind": self.kind,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "z": round(self.z, 4),
        }


class TrainingWorld:
    dynamic_cargo = False

    def __init__(self, cargo=None, task="demo"):
        self.task = task
        self.cargo = cargo if cargo is not None else [
            Cargo("cargo_1", "hypothesis", 0.55, 0.0),
            Cargo("cargo_2", "discovery", 1.3, 0.5),
        ]
        self.held = None
        self.pickups = 0
        self.placements = 0
        self.previous_lift = 0.0
        self.pickup_armed = True
        self.last_event = None
        self.lowering = set()
        self.drop_targets = {}
        if task == "crate_placement":
            self.cargo = [Cargo("cargo_1", "hypothesis", TASK1_START_X + FORK_CARGO_X, 0, 0.067)]
            self.held = "cargo_1"
            self.pickup_armed = False

    @classmethod
    def from_file(cls, path):
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        cargo = [Cargo(item["id"], item["kind"], item["x"], item["y"], item.get("z"))
                 for item in data["cargo"]]
        if len({item.id for item in cargo}) != len(cargo):
            raise ValueError("Cargo identifiers must be unique")
        return cls(cargo)

    def sync_cargo(self, positions):
        for item in self.cargo:
            if item.id in positions:
                x, y, z = positions[item.id]
                item.x, item.y, item.z = float(x), float(y), float(z)

    def sensing_rectangles(self):
        return [(cargo.x, cargo.y, cargo.size / 2, cargo.size / 2)
                for cargo in self.cargo if cargo.id != self.held]

    def cargo_pose(self, cargo_id):
        cargo = next(cargo for cargo in self.cargo if cargo.id == cargo_id)
        return cargo.x, cargo.y, cargo.z

    def update(self, base_x, base_y, yaw, lift_m, base_z=0.105, dt=0.005):
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        for cargo in self.cargo:
            if cargo.id in self.lowering:
                target = self.drop_targets[cargo.id]
                cargo.z = max(target, cargo.z - 0.45 * dt)
                if cargo.z <= target + 1e-6:
                    self.lowering.remove(cargo.id)
                    del self.drop_targets[cargo.id]
        if self.held is None:
            if lift_m <= 0.02 and all(math.hypot(cargo.x - base_x, cargo.y - base_y) > 0.60
                                          for cargo in self.cargo):
                self.pickup_armed = True
            rising = self.previous_lift <= 0.05 and lift_m > 0.05
            if self.pickup_armed and rising:
                candidates = []
                for cargo in self.cargo:
                    if cargo.id in self.lowering or not cargo.size / 2 - 1e-6 <= cargo.z <= 0.06:
                        continue
                    relative_x = (cargo.x - base_x) * cos_yaw + (cargo.y - base_y) * sin_yaw
                    relative_y = -(cargo.x - base_x) * sin_yaw + (cargo.y - base_y) * cos_yaw
                    if 0.22 <= relative_x <= 0.38 and abs(relative_y) <= 0.05:
                        candidates.append((abs(relative_x - FORK_CARGO_X), cargo))
                if candidates:
                    self.held = min(candidates, key=lambda item: item[0])[1].id
                    self.pickups += 1
                    self.last_event = "pickup"
                    self.pickup_armed = False
        if self.held is not None:
            cargo = next(cargo for cargo in self.cargo if cargo.id == self.held)
            cargo.x = base_x + FORK_CARGO_X * cos_yaw
            cargo.y = base_y + FORK_CARGO_X * sin_yaw
            cargo.z = cargo.size / 2 + max(0, base_z + FORK_JOINT_Z + FORK_TOP_Z + lift_m)
            if lift_m <= 0.018 and self.previous_lift > 0.018:
                target = self._stack_height(cargo) if self.task == "demo" else CARGO_HEIGHT / 2
                self.held = None
                self.lowering.add(cargo.id)
                self.drop_targets[cargo.id] = target
                self.placements += 1
                self.last_event = "release"
                self.pickup_armed = False
        self.previous_lift = float(lift_m)

    def _stack_height(self, cargo):
        level = CARGO_HEIGHT / 2
        for other in self.cargo:
            if other.id != cargo.id and math.hypot(other.x - cargo.x, other.y - cargo.y) <= 0.07:
                level = max(level, other.z + CARGO_HEIGHT)
        return level

    def summary(self):
        return {
            "cargo": [cargo.as_dict() for cargo in self.cargo],
            "held_cargo_id": self.held,
            "pickups": self.pickups,
            "placements": self.placements,
            "lowering": sorted(self.lowering),
            "last_event": self.last_event,
        }
