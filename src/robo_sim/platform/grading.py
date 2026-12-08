import math


RULE_KINDS = {"unload_forks", "tower_state", "carry_cube", "cargo_untouched", "box_answer", "answer_bay", "start_in_zone", "finish_in_zone", "start_fully_in_zone", "finish_intersects_zone", "zone_sequence", "line_observed", "robot_near_line", "robot_stopped", "distance_traveled", "servo_range", "cross_line_fully", "turn_after_cross"}


def validate_grading(task, arena):
    grading = task.get("grading")
    if not isinstance(grading, dict) or grading.get("type") not in ("all", "points"):
        raise ValueError(f"Task {task['id']} requires a grading configuration")
    checks = grading.get("checks")
    if not isinstance(checks, list) or not checks:
        raise ValueError(f"Task {task['id']} has no grading checks")
    boxes = []
    for item in task.get("cargo", []):
        side = item["size_m"]
        center = item["center_m"]
        if not math.isfinite(side) or side <= 0 or len(center) not in (2, 3) or not all(map(math.isfinite, center)):
            raise ValueError(f"Invalid cargo dimensions: {item['id']}")
        half = side / 2
        x, y = center[:2]
        z = center[2] if len(center) == 3 else half
        if z < half - 1e-9 or abs(x) + half > arena.size[0]/2 or abs(y) + half > arena.size[1]/2:
            raise ValueError(f"Cargo starts outside arena: {item['id']}")
        for other, ox, oy, oz, oh in boxes:
            if other == item["id"] or max(abs(x-ox), abs(y-oy), abs(z-oz)) < half + oh - 1e-9:
                raise ValueError(f"Repeated or overlapping cargo: {item['id']}")
        for obstacle in arena.obstacles.values():
            ox, oy = obstacle["center_m"]
            sx, sy, sz = obstacle["size_m"]
            if abs(x-ox) < half + sx/2 and abs(y-oy) < half + sy/2 and z-half < sz-1e-9:
                raise ValueError(f"Cargo starts inside obstacle: {item['id']}")
        boxes.append((item["id"], x, y, z, half))
    for check in checks:
        kind = check.get("type")
        if kind not in RULE_KINDS:
            raise ValueError(f"Unsupported grading check: {kind}")
        if kind in ("start_in_zone", "finish_in_zone", "start_fully_in_zone", "finish_intersects_zone") and check.get("zone") not in arena.zones:
            raise ValueError(f"Unknown grading zone: {check.get('zone')}")
        if kind == "answer_bay" and any(check.get(parity) not in arena.zones for parity in ("even", "odd")):
            raise ValueError("answer_bay requires two known zones")
        if kind == "carry_cube" and (check.get("zone") not in arena.zones or
                                     not any(item["id"] == check.get("cargo") for item in task.get("cargo", []))):
            raise ValueError("carry_cube requires a known cargo item and destination")
        if kind == "zone_sequence":
            zones = check.get("zones")
            if not isinstance(zones, list) or not zones or any(zone not in arena.zones for zone in zones):
                raise ValueError("zone_sequence requires known zones")
            dwell = float(check.get("min_dwell_s", 0))
            max_speed = float(check.get("max_speed_m_s", 0.1))
            if dwell < 0 or max_speed <= 0 or not math.isfinite(dwell + max_speed):
                raise ValueError("Invalid zone_sequence thresholds")
        if kind in ("robot_near_line", "line_observed") and check.get("line") not in arena.lines:
            raise ValueError(f"Unknown grading line: {check.get('line')}")
        if kind == "robot_near_line" and float(check.get("max_distance_m", -1)) <= 0:
            raise ValueError("robot_near_line requires positive max_distance_m")
        if kind == "robot_stopped" and float(check.get("max_speed_m_s", -1)) <= 0:
            raise ValueError("robot_stopped requires positive max_speed_m_s")
        if kind == "servo_range" and float(check.get("min_range_rad", -1)) <= 0:
            raise ValueError("servo_range requires positive min_range_rad")
        if kind == "distance_traveled" and float(check.get("min_distance_m", -1)) <= 0:
            raise ValueError("distance_traveled requires positive min_distance_m")
        if kind in ("cross_line_fully", "turn_after_cross"):
            if check.get("line") not in arena.lines:
                raise ValueError("Unknown crossing line")
            if check.get("axis") not in ("x", "y") or check.get("side") not in ("positive", "negative"):
                raise ValueError("Crossing requires axis and side")
            if float(check.get("clearance_m", 0)) <= 0:
                raise ValueError("Crossing requires positive clearance")
            if kind == "turn_after_cross" and not (0 < float(check.get("min_angle_rad", 0)) <= math.pi):
                raise ValueError("Invalid turning threshold")
    return True


def traveled_distance(records):
    return sum(math.hypot(current["world"]["x"] - previous["world"]["x"],
                          current["world"]["y"] - previous["world"]["y"])
               for previous, current in zip(records, records[1:]))


def ending_speed(records):
    last = records[-1]
    earlier = records[0]
    for record in reversed(records[:-1]):
        earlier = record
        if last["time_s"] - record["time_s"] >= 0.20 - 1e-9:
            break
    elapsed = last["time_s"] - earlier["time_s"]
    if elapsed <= 0:
        return math.inf
    return math.hypot(last["world"]["x"] - earlier["world"]["x"],
                      last["world"]["y"] - earlier["world"]["y"]) / elapsed


def zone_sequence_satisfied(arena, records, check):
    start_index = 0
    required_duration = float(check.get("min_dwell_s", 0))
    max_speed = float(check.get("max_speed_m_s", 0.1))

    for zone_id in check["zones"]:
        stationary_duration = 0.0
        found = False
        previous = None
        for index in range(start_index, len(records)):
            current = records[index]
            world = current["world"]
            inside = arena.point_in_zone(world["x"], world["y"], zone_id)
            if inside and required_duration == 0:
                found = True
            if required_duration > 0:
                if inside and previous is not None:
                    elapsed = current["time_s"] - previous["time_s"]
                    distance = math.hypot(world["x"] - previous["world"]["x"],
                                          world["y"] - previous["world"]["y"])
                    if elapsed > 0 and distance / elapsed <= max_speed:
                        stationary_duration += elapsed
                    else:
                        stationary_duration = 0.0
                else:
                    stationary_duration = 0.0
                found = stationary_duration >= required_duration
            if found:
                start_index = index + 1
                break
            previous = current
        if not found:
            return False
    return True


def footprint_extent(robot_profile, yaw):
    length, width = (robot_profile or {}).get("footprint_m", [0.0, 0.0])
    return ((abs(math.cos(yaw)) * length + abs(math.sin(yaw)) * width) / 2,
            (abs(math.sin(yaw)) * length + abs(math.cos(yaw)) * width) / 2)


def robot_in_zone(arena, world, zone_id, fully, robot_profile):
    zone = arena.zones[zone_id]
    center_x, center_y = zone["center_m"]
    half_width, half_height = (number / 2 for number in zone["size_m"])
    extent_x, extent_y = footprint_extent(robot_profile, world["yaw_rad"])
    delta_x = abs(world["x"] - center_x)
    delta_y = abs(world["y"] - center_y)
    if fully:
        return delta_x + extent_x <= half_width and delta_y + extent_y <= half_height
    return delta_x <= half_width + extent_x and delta_y <= half_height + extent_y


def crossing_records(arena, records, check, robot_profile=None):
    line = arena.lines[check["line"]]
    axis_index = 0 if check["axis"] == "x" else 1
    position = (line["start_m"][axis_index] + line["end_m"][axis_index]) / 2
    clearance = float(check["clearance_m"])
    direction = 1 if check["side"] == "positive" else -1
    key = check["axis"]
    crossings = []
    for index, record in enumerate(records):
        extent = footprint_extent(robot_profile, record["world"]["yaw_rad"])[axis_index]
        if direction * (record["world"][key] - position) >= max(clearance, extent + .003):
            crossings.append((index, record))
    return crossings


def turn_after_cross_satisfied(arena, records, check, robot_profile=None):
    crossings = crossing_records(arena, records, check, robot_profile)
    if not crossings:
        return False
    first_index, first = crossings[0]
    initial_yaw = first["world"]["yaw_rad"]
    target = float(check["min_angle_rad"])
    return any(abs(math.atan2(math.sin(record["world"]["yaw_rad"] - initial_yaw),
                              math.cos(record["world"]["yaw_rad"] - initial_yaw))) >= target
               for record in records[first_index + 1:])


def grade_task(task, arena, records, status, mounts, robot_profile=None):
    validate_grading(task, arena)
    if not records:
        return {"task": task["id"], "success": False, "score": 0, "checks": {}}
    first = records[0]
    final = records[-1]
    results = {}
    for check in task["grading"]["checks"]:
        kind = check["type"]
        label = check.get("id", kind)
        if label in results:
            raise ValueError(f"Repeated grading check id: {label}")
        if kind == "start_in_zone":
            passed = arena.point_in_zone(first["world"]["x"], first["world"]["y"], check["zone"])
        elif kind == "finish_in_zone":
            passed = arena.point_in_zone(final["world"]["x"], final["world"]["y"], check["zone"])
        elif kind == "start_fully_in_zone":
            passed = robot_in_zone(arena, first["world"], check["zone"], True, robot_profile)
        elif kind == "finish_intersects_zone":
            passed = robot_in_zone(arena, final["world"], check["zone"], False, robot_profile)
        elif kind == "zone_sequence":
            passed = zone_sequence_satisfied(arena, records, check)
        elif kind == "line_observed":
            passed = any(any(bool(record["observation"].get(sensor_name)) and
                             arena.line_detected(record["world"]["x"], record["world"]["y"],
                                                 record["world"]["yaw_rad"], mounts[mount_name], check["line"])
                             for sensor_name, mount_name in (("line_left", "line_left"), ("line_right", "line_right")))
                         for record in records)
        elif kind == "robot_near_line":
            passed = arena.distance_to_line(final["world"]["x"], final["world"]["y"], check["line"]) <= check["max_distance_m"]
        elif kind == "robot_stopped":
            passed = ending_speed(records) <= check["max_speed_m_s"]
        elif kind == "distance_traveled":
            passed = traveled_distance(records) >= check["min_distance_m"]
        elif kind == "cross_line_fully":
            passed = bool(crossing_records(arena, records, check, robot_profile))
        elif kind == "turn_after_cross":
            passed = turn_after_cross_satisfied(arena, records, check, robot_profile)
        elif kind == "unload_forks":
            crate = final["world"]["cargo"][0]
            zone = arena.zones[check["zone"]]
            carried = [r["world"]["cargo"][0]["x"] for r in records if r["world"]["cargo"][0]["z"] > .12]
            passed = (carried and max(carried) - min(carried) >= .2 and
                      abs(crate["x"] - zone["center_m"][0]) < .045 and abs(crate["y"]) < .04 and
                      .09 < crate["z"] < .10 and crate["x"] - final["world"]["x"] > .48)
        elif kind == "tower_state":
            items = {item["id"]: item for item in final["world"]["cargo"]}
            base, top = items["base"], items["top"]
            if check["action"] == "knock":
                passed = (_box_in_zone_xy(base["x"], base["y"], arena.zones["origin"], True) and
                          top["z"] < .03 and math.hypot(top["x"] - base["x"], top["y"] - base["y"]) > .04)
            else:
                passed = (_box_in_zone_xy(base["x"], base["y"], arena.zones["target"], True) and top["z"] > .054 and
                          math.hypot(top["x"] - base["x"], top["y"] - base["y"]) < .02)
        elif kind == "carry_cube":
            carried = []
            farthest = 0
            for record in records:
                cube = next(item for item in record["world"]["cargo"] if item["id"] == check["cargo"])
                grip = record["world"].get("grip", {}).get(check["cargo"], {})
                if grip.get("supported") and grip["clearance_m"] >= grip["required_clearance_m"]:
                    if not carried:
                        carried = [cube["x"], cube["y"]]
                    farthest = max(farthest, math.hypot(cube["x"] - carried[0], cube["y"] - carried[1]))
                else:
                    carried = []
            zone = arena.zones[check["zone"]]
            inside = all(abs(cube[axis] - center) + .035 <= size / 2
                         for axis, center, size in zip(("x", "y"), zone["center_m"], zone["size_m"]))
            clear = math.hypot(final["world"]["x"] - cube["x"], final["world"]["y"] - cube["y"]) > .32
            passed = farthest >= .20 and inside and .018 <= cube["z"] <= .023 and clear
        elif kind == "cargo_untouched":
            initial = {item["id"]: (item["x"], item["y"], item["z"]) for item in first["world"]["cargo"]
                       if item["kind"] == check["kind"]}
            passed = all(math.dist(initial[item["id"]], (item["x"], item["y"], item["z"])) < .016
                         for record in records for item in record["world"]["cargo"] if item["id"] in initial)
        elif kind == "answer_bay":
            digits = [int(value) for value in final["display"] if value.isdecimal()]
            zone = check["odd"] if sum(digits) % 2 else check["even"]
            passed = bool(digits) and arena.point_in_zone(final["world"]["x"], final["world"]["y"], zone)
        elif kind == "box_answer":
            passed = final["display"] in task["expected_display"]
        elif kind == "servo_range":
            values = [record["observation"].get("servo_rad") for record in records]
            values = [float(value) for value in values if value is not None]
            passed = bool(values) and max(values) - min(values) >= check["min_range_rad"]
        results[label] = bool(passed)
    success = (status == "complete" and all(results.values()) and
               final["time_s"] <= task["duration_s"] + 1e-6)
    details = {}
    score = int(success)
    if task["grading"]["type"] == "points":
        score = sum(results.values())
        details["maximum"] = len(results)
    elif "box_answer" in results:
        options = task["expected_display"]
        answer = final["display"]
        size = len(options[0])
        correct = max(sum(a == b for a, b in zip(answer, option)) for option in options) if len(answer) == size else 0
        score = correct + int(success)
        details.update(correct_symbols=correct, maximum_training=size + 1)
    return {"task": task["id"], "success": bool(success), "score": score, **details,
            "checks": results, "distance_traveled_m": round(traveled_distance(records), 4),
            "final_speed_m_s": round(ending_speed(records), 4)}


def validate_warehouse(task, scene):
    objects = task.get('objects', {})
    for key in ('single', 'double', 'triple'):
        if not isinstance(objects.get(key), int) or objects[key] < 0:
            raise ValueError(f'Invalid warehouse count: {key}')
    if objects['single'] + objects['double'] + objects['triple'] > 10:
        raise ValueError('Too many warehouse objects')
    if float(objects.get('cube_size_m', 0)) != 0.04:
        raise ValueError('Warehouse cube sides must equal 0.04 m')
    for index in range(10):
        if f'control_{index}' not in scene.zones or f'cell_{index}' not in scene.zones:
            raise ValueError(f'Missing warehouse control/cell {index}')
    if 'start' not in scene.zones or 'finish' not in scene.zones:
        raise ValueError('Missing warehouse start or finish')
    if task.get('grading', {}).get('type') != 'warehouse_v1':
        raise ValueError('Wrong warehouse grading type')
    return True


def expected_zone_leds(task, height):
    if task['objects']['triple']:
        return (height == 1, height == 2, height == 3)
    return (height == 0, height == 1, height == 2)


def expected_final_leds(task, layout):
    if task['objects']['triple']:
        categories = (1, 2, 3)
    else:
        categories = (0, 1, 2)
    return tuple(bool(sum(index for index, height in layout.items() if height == category) % 2)
                 for category in categories)


def _leds(record):
    return tuple(bool(value) for value in record.get('command', {}).get('leds', (False, False, False)))


def startup_indication(task, records):
    if task['objects']['triple']:
        phases = [((True, False, False), .30), ((False, True, False), .30),
                  ((False, False, True), .30), ((False, False, False), 1.0)]
    else:
        phases = [((True, True, True), 1.0), ((False, False, False), 1.0)]
    cursor = 0.0
    for state, duration in phases:
        samples = [record for record in records if cursor - 1e-7 <= record['time_s'] < cursor + duration - 1e-7]
        if len(samples) < 2 or any(_leds(record) != state for record in samples):
            return False
        cursor += duration
    return True


def _motion_speed(previous, current):
    elapsed = current['time_s'] - previous['time_s']
    if elapsed <= 0:
        return math.inf
    return math.hypot(current['world']['x'] - previous['world']['x'],
                      current['world']['y'] - previous['world']['y']) / elapsed


def warehouse_visits(task, layout, scene, records, robot_profile):
    from_index = 1
    passed = []
    for cell in range(10):
        zone = f'control_{cell}'
        count = 0.0
        indicated = False
        signal = expected_zone_leds(task, layout[cell])
        found = False
        for index in range(from_index, len(records)):
            previous, current = records[index - 1], records[index]
            elapsed = current['time_s'] - previous['time_s']
            inside = robot_in_zone(scene, current['world'], zone, False, robot_profile)
            stopped = _motion_speed(previous, current) <= .01 and abs(current["observation"].get("yaw_rate_rad_s", 0)) < .12
            if elapsed > 0 and inside and stopped:
                count += elapsed
                indicated = indicated or _leds(current) == signal
            else:
                count = 0
                indicated = False
            if count >= 1.0 - 1e-6 and indicated:
                found = True
                from_index = index + 1
                break
        passed.append(found)
    return passed


def _box_in_zone(item, zone, require_inside):
    return _box_in_zone_xy(item.x, item.y, zone, require_inside)


def _box_in_zone_xy(x, y, zone, require_inside):
    cx, cy = zone['center_m']
    half_x, half_y = (value / 2 for value in zone['size_m'])
    delta_x, delta_y = abs(x - cx), abs(y - cy)
    if require_inside:
        return delta_x + .02 < half_x - .0005 and delta_y + .02 < half_y - .0005
    return delta_x < half_x + .02 and delta_y < half_y + .02


def grade_warehouse(task, scene, records, status, world, robot_profile):
    validate_warehouse(task, scene)
    from robo_sim.platform.warehouse import initial_layout
    layout = world.initial
    if not records:
        return {'task': task['id'], 'success': False, 'score': 0, 'maximum_automatic': 29,
                'checks': {}}
    first, final = records[0], records[-1]
    did_start = robot_in_zone(scene, first['world'], 'start', True, robot_profile)
    departed = any(not robot_in_zone(scene, record['world'], 'start', False, robot_profile)
                   for record in records)
    startup = startup_indication(task, records)
    visits = warehouse_visits(task, layout, scene, records, robot_profile)
    cube_map = {(item.cell, item.level): item for item in world.cargo}
    pushed = []
    towers_ok = True
    for cell, levels in layout.items():
        if levels == 1:
            pushed.append(not _box_in_zone(cube_map[(cell, 0)], scene.zones[f'cell_{cell}'], False))
        if levels > 1:
            towers_ok = towers_ok and all(_box_in_zone(cube_map[(cell, layer)],
                                                            scene.zones[f'cell_{cell}'], True)
                                           for layer in range(levels))
    final_stop = ending_speed(records) <= .07
    finish = robot_in_zone(scene, final['world'], 'finish', False, robot_profile)
    final_leds = _leds(final) == expected_final_leds(task, layout)
    weights = task['grading']['scores']
    checks = dict(start_pose=did_start, startup_leds=startup, start_departed=departed,
                  control_visits=visits, pushed_singles=pushed, towers_untouched=towers_ok,
                  finish_zone=finish, finish_stopped=final_stop, final_indication=final_leds)
    points = (weights['start'] * bool(did_start and startup and departed) +
              weights['control_each'] * sum(visits) +
              weights['push_each'] * sum(pushed) +
              weights['towers'] * bool(any(pushed) and towers_ok) +
              weights['finish'] * bool(finish and final_stop and final_leds))
    complete = bool(status == 'complete' and points == 29)
    return dict(task=task['id'], success=complete, score=int(points), maximum_automatic=29,
                checks=checks,
                initial_seed=world.seed, expected_final_leds=list(expected_final_leds(task, layout)))
