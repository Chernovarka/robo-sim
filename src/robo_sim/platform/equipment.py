from pathlib import Path
from xml.etree import ElementTree as ET


def attach_equipment(urdf_path, attachment, directory):
    robot = ET.parse(urdf_path)
    for mesh in robot.findall(".//mesh"):
        mesh.set("filename", str((urdf_path.parent / mesh.attrib["filename"]).resolve()))
    parts = ET.parse(attachment).getroot()
    servo_joint = robot.find("joint[@name='servo_joint']")
    servo_joint.find("limit").set("upper", parts.attrib["servo_max_rad"])
    if "servo_speed_rad_s" in parts.attrib:
        servo_joint.find("limit").set("velocity", parts.attrib["servo_speed_rad_s"])
    if "servo_pivot_z_m" in parts.attrib:
        origin = servo_joint.find("origin")
        x, y, _ = origin.attrib["xyz"].split()
        height = parts.attrib["servo_pivot_z_m"]
        origin.set("xyz", f"{x} {y} {height}")
        shaft = robot.find(".//visual[@name='motor_shaft']/origin")
        if shaft is not None:
            _, offset, _ = shaft.get("xyz").split()
            shaft.set("xyz", f"{x} {offset} {height}")
    mounts = parts.find("base_geometry")
    if mounts is not None:
        base = robot.find("link[@name='base_link']")
        for mount in mounts:
            old = base.find(f"{mount.tag}[@name='{mount.get('name')}']")
            if old is not None:
                base.remove(old)
            base.append(mount)
        parts.remove(mounts)
    replacement = parts.find("arm_geometry")
    if replacement is not None:
        arm = robot.find("link[@name='servo_arm']")
        for element in list(arm):
            if element.tag in ("visual", "collision") or replacement.find(element.tag) is not None:
                arm.remove(element)
        arm.extend(replacement)
        parts.remove(replacement)
    robot.getroot().extend(parts)
    path = Path(directory) / urdf_path.name
    robot.write(path)
    return path


def equipment_actions(task, robot):
    equipment = task.get("equipment")
    if equipment is None:
        return {}
    if equipment not in ("side_clamp", "scoop_tray") or "servo" not in robot["actions"]:
        raise ValueError(f"Unsupported equipment {equipment} for {robot['id']}")
    path = Path(__file__).resolve().parents[3] / "catalog/equipment" / f"{equipment}.xml"
    parts = ET.parse(path).getroot()
    maximum = float(parts.attrib["servo_max_rad"])
    actions = {"servo": dict(robot["actions"]["servo"], max_rad=maximum)}
    if "servo_speed_rad_s" in parts.attrib:
        actions["servo"]["max_speed_rad_s"] = float(parts.attrib["servo_speed_rad_s"])
    if equipment == "side_clamp":
        actions["clamp"] = {"kind": "position"}
    return actions
