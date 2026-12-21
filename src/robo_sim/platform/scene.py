import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET


def numbers(value, count, label):
    if not isinstance(value, list) or len(value) != count:
        raise ValueError(f"{label} must contain {count} numbers")
    result = [float(number) for number in value]
    if not all(math.isfinite(number) for number in result):
        raise ValueError(f"{label} must contain finite numbers")
    return result


def positive(value, label):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise ValueError(f"{label} must be positive")
    return number


def color(value):
    rgba = numbers(value, 4, "color")
    if not all(0 <= number <= 1 for number in rgba):
        raise ValueError("Color components must be between 0 and 1")
    return rgba


def distance_to_segment(x, y, start, end):
    delta_x = end[0] - start[0]
    delta_y = end[1] - start[1]
    length_squared = delta_x * delta_x + delta_y * delta_y
    if length_squared == 0:
        return math.hypot(x - start[0], y - start[1])
    fraction = max(0, min(1, ((x - start[0]) * delta_x + (y - start[1]) * delta_y) / length_squared))
    return math.hypot(x - (start[0] + fraction * delta_x), y - (start[1] + fraction * delta_y))


class ArenaScene:
    def __init__(self, manifest, task=None):
        if task and task.get("arena_setup"):
            setup = manifest.get("setups", {}).get(task["arena_setup"])
            if not isinstance(setup, dict) or setup.keys() - {"zones", "lines", "obstacles"}:
                raise ValueError(f"Invalid setup for arena {manifest['id']}")
            manifest = {**manifest, **setup}
        self.manifest = manifest
        self.id = manifest["id"]
        self.size = numbers(manifest["size_m"], 2, "size_m")
        if min(self.size) <= 0:
            raise ValueError("Arena dimensions must be positive")
        self.floor_color = color(manifest.get("floor_color", [0.87, 0.88, 0.90, 1]))
        self.walls = manifest.get("walls", {})
        self.wall_height = positive(self.walls.get("height_m", 0.18), "wall height")
        self.wall_thickness = positive(self.walls.get("thickness_m", 0.06), "wall thickness")
        self.wall_color = color(self.walls.get("color", [0.38, 0.40, 0.45, 1]))
        self.zones = {}
        self.lines = {}
        self.obstacles = {}
        identifiers = set()
        for group, target in (("zones", self.zones), ("lines", self.lines), ("obstacles", self.obstacles)):
            items = manifest.get(group, [])
            if group == "lines" and task:
                items = [*items, *task.get("arena_lines", [])]
            for item in items:
                identifier = item["id"]
                if not isinstance(identifier, str) or not identifier or identifier in identifiers:
                    raise ValueError(f"Invalid or repeated object id: {identifier}")
                identifiers.add(identifier)
                target[identifier] = item
                color(item["color"])
                if group == "zones":
                    if item.get("shape") != "rectangle":
                        raise ValueError(f"Unsupported zone shape: {identifier}")
                    numbers(item["center_m"], 2, identifier)
                    dimensions = numbers(item["size_m"], 2, identifier)
                    if min(dimensions) <= 0:
                        raise ValueError(f"Invalid zone size: {identifier}")
                elif group == "lines":
                    points = item.get("points_m", [item.get("start_m"), item.get("end_m")])
                    if not isinstance(points, list) or len(points) < 2:
                        raise ValueError(f"Line requires at least two points: {identifier}")
                    points = [numbers(point, 2, identifier) for point in points]
                    if any(first == second for first, second in zip(points, points[1:])):
                        raise ValueError(f"Line has a zero-length segment: {identifier}")
                    positive(item["width_m"], identifier)
                else:
                    if item.get("shape") != "box":
                        raise ValueError(f"Unsupported obstacle shape: {identifier}")
                    numbers(item["center_m"], 2, identifier)
                    dimensions = numbers(item["size_m"], 3, identifier)
                    if min(dimensions) <= 0:
                        raise ValueError(f"Invalid obstacle size: {identifier}")
        half_x, half_y = self.size[0] / 2, self.size[1] / 2
        for item in self.zones.values():
            x, y = item["center_m"]
            sx, sy = item["size_m"]
            if abs(x) + sx / 2 > half_x or abs(y) + sy / 2 > half_y:
                raise ValueError(f"Zone outside arena: {item['id']}")
        for item in self.lines.values():
            for point in item.get("points_m", [item.get("start_m"), item.get("end_m")]):
                if abs(point[0]) > half_x or abs(point[1]) > half_y:
                    raise ValueError(f"Line outside arena: {item['id']}")
        for item in self.obstacles.values():
            x, y = item["center_m"]
            sx, sy, _ = item["size_m"]
            if abs(x) + sx / 2 > half_x or abs(y) + sy / 2 > half_y:
                raise ValueError(f"Obstacle outside arena: {item['id']}")

    @classmethod
    def from_file(cls, path, task=None):
        manifest = json.loads(Path(path).read_text(encoding="utf-8"))
        if manifest.get("schema_version") != 1 or manifest.get("runner") != "scene_v1":
            raise ValueError("Unsupported arena scene format")
        return cls(manifest, task)

    def shapes(self):
        half_x, half_y = self.size[0] / 2, self.size[1] / 2
        thickness = self.wall_thickness
        wall_height = self.wall_height
        shapes = [{"id": "floor", "position": [0, 0, -0.05], "dimensions": [self.size[0], self.size[1], 0.1],
                   "color": self.floor_color, "collision": True, "yaw": 0}]
        for identifier, position, dimensions in (
            ("wall_north", [0, half_y + thickness / 2, wall_height / 2], [self.size[0] + 2 * thickness, thickness, wall_height]),
            ("wall_south", [0, -half_y - thickness / 2, wall_height / 2], [self.size[0] + 2 * thickness, thickness, wall_height]),
            ("wall_east", [half_x + thickness / 2, 0, wall_height / 2], [thickness, self.size[1], wall_height]),
            ("wall_west", [-half_x - thickness / 2, 0, wall_height / 2], [thickness, self.size[1], wall_height]),
        ):
            shapes.append({"id": identifier, "position": position, "dimensions": dimensions,
                           "color": self.wall_color, "collision": True, "yaw": 0})
        for item in self.zones.values():
            shapes.append({"id": item["id"], "position": [*item["center_m"], 0.00045],
                           "dimensions": [*item["size_m"], 0.0001], "color": item["color"],
                           "collision": False, "yaw": 0})
        digit_parts = {
            '0': 'abcdef', '1': 'bc', '2': 'abged', '3': 'abgcd',
            '4': 'fgbc', '5': 'afgcd', '6': 'afgecd', '7': 'abc',
            '8': 'abcdefg', '9': 'abfgcd',
        }
        locations = {
            'a': (0, .013, 0), 'b': (.010, .0065, math.pi / 2),
            'c': (.010, -.0065, math.pi / 2), 'd': (0, -.013, 0),
            'e': (-.010, -.0065, math.pi / 2), 'f': (-.010, .0065, math.pi / 2),
            'g': (0, 0, 0),
        }
        for item in self.zones.values():
            if not item['id'].startswith('cell_'):
                continue
            digit = item['id'].split('_')[-1]
            if digit not in digit_parts:
                continue
            cx, cy = item['center_m']
            y = cy + (.076 if cy > 0 else -.076)
            for part in digit_parts[digit]:
                dx, dy, angle = locations[part]
                shapes.append({'id': f"label_{digit}_{part}",
                               'position': [cx + dx, y + dy, .00155],
                               'dimensions': [.023 if angle == 0 else .013, .0028, .0001],
                               'color': [.08, .11, .13, 1],
                               'collision': False, 'yaw': angle})
        for item in self.lines.values():
            points = item.get("points_m", [item.get("start_m"), item.get("end_m")])
            for index, (start, end) in enumerate(zip(points, points[1:])):
                shapes.append({"id": item["id"] if len(points) == 2 else f"{item['id']}_segment_{index}",
                               "position": [(start[0] + end[0]) / 2, (start[1] + end[1]) / 2, 0.001],
                               "dimensions": [math.dist(start, end) + item["width_m"], item["width_m"], 0.0001],
                               "color": item["color"], "collision": False,
                               "yaw": math.atan2(end[1] - start[1], end[0] - start[0])})
        for item in self.obstacles.values():
            height = item["size_m"][2]
            shapes.append({"id": item["id"], "position": [*item["center_m"], height / 2],
                           "dimensions": item["size_m"], "color": item["color"],
                           "collision": True, "yaw": 0})
        return shapes

    def add_pybullet(self, physics):
        identifiers = {}
        for shape in self.shapes():
            half = [value / 2 for value in shape["dimensions"]]
            collision_id = physics.createCollisionShape(physics.GEOM_BOX, halfExtents=half) if shape["collision"] else -1
            visual_id = physics.createVisualShape(physics.GEOM_BOX, halfExtents=half, rgbaColor=shape["color"])
            rotation = physics.getQuaternionFromEuler([0, 0, shape["yaw"]])
            body_id = physics.createMultiBody(baseMass=0, baseCollisionShapeIndex=collision_id,
                                              baseVisualShapeIndex=visual_id, basePosition=shape["position"],
                                              baseOrientation=rotation)
            identifiers[shape["id"]] = body_id
        return identifiers

    def add_mujoco(self, root):
        worldbody = root.find("worldbody")
        if worldbody is None:
            raise ValueError("Missing MJCF worldbody")
        for geom in list(worldbody.findall("geom")):
            worldbody.remove(geom)
        for shape in self.shapes():
            attributes = {"name": f"arena_{shape['id']}", "type": "box",
                          "pos": " ".join(str(value) for value in shape["position"]),
                          "size": " ".join(str(value / 2) for value in shape["dimensions"]),
                          "rgba": " ".join(str(value) for value in shape["color"])}
            if shape["yaw"]:
                attributes["euler"] = f"0 0 {shape['yaw']}"
            if not shape["collision"]:
                attributes.update({"contype": "0", "conaffinity": "0", "group": "1"})
            ET.SubElement(worldbody, "geom", attributes)
        return root

    def point_in_zone(self, x, y, zone_id):
        item = self.zones[zone_id]
        center_x, center_y = item["center_m"]
        width, height = item["size_m"]
        return abs(x - center_x) <= width / 2 and abs(y - center_y) <= height / 2

    def distance_to_line(self, x, y, line_id):
        item = self.lines[line_id]
        points = item.get("points_m", [item.get("start_m"), item.get("end_m")])
        return min(distance_to_segment(x, y, start, end) for start, end in zip(points, points[1:]))

    def line_detected(self, x, y, yaw, mount, line_id=None):
        local_x, local_y = mount[:2]
        sensor_x = x + local_x * math.cos(yaw) - local_y * math.sin(yaw)
        sensor_y = y + local_x * math.sin(yaw) + local_y * math.cos(yaw)
        return any((line_id is None or identifier == line_id) and item.get("sensed", True) and
                   self.distance_to_line(sensor_x, sensor_y, identifier) <= item["width_m"] / 2 + 0.006
                   for identifier, item in self.lines.items())

    def blocks_rectangle(self, x, y, yaw, rectangle):
        offset_x, offset_y, length, width = rectangle
        c, s = math.cos(yaw), math.sin(yaw)
        x += c * offset_x - s * offset_y
        y += s * offset_x + c * offset_y
        extent_x = (length * abs(c) + width * abs(s)) / 2
        extent_y = (length * abs(s) + width * abs(c)) / 2
        if abs(x) + extent_x > self.size[0] / 2 or abs(y) + extent_y > self.size[1] / 2:
            return True
        for obstacle in self.obstacles.values():
            cx, cy = obstacle['center_m']
            dx, dy = x - cx, y - cy
            hx, hy = [v / 2 for v in obstacle['size_m'][:2]]
            if (abs(dx) < hx + extent_x and abs(dy) < hy + extent_y and
                abs(c * dx + s * dy) < length / 2 + hx * abs(c) + hy * abs(s) and
                abs(-s * dx + c * dy) < width / 2 + hx * abs(s) + hy * abs(c)):
                return True
        return False

    def sensing_rectangles(self):
        rectangles = [(item["center_m"][0], item["center_m"][1], item["size_m"][0] / 2, item["size_m"][1] / 2)
                      for item in self.obstacles.values()]
        half_x, half_y = self.size[0] / 2, self.size[1] / 2
        thickness = self.wall_thickness
        rectangles.extend([(0, half_y + thickness / 2, half_x + thickness, thickness / 2),
                           (0, -half_y - thickness / 2, half_x + thickness, thickness / 2),
                           (half_x + thickness / 2, 0, thickness / 2, half_y + thickness),
                           (-half_x - thickness / 2, 0, thickness / 2, half_y + thickness)])
        return rectangles
