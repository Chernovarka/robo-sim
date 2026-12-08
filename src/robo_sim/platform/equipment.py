from pathlib import Path
from xml.etree import ElementTree as ET


def attach_equipment(urdf_path, attachment, directory):
    robot = ET.parse(urdf_path)
    for mesh in robot.findall(".//mesh"):
        mesh.set("filename", str((urdf_path.parent / mesh.attrib["filename"]).resolve()))
    parts = ET.parse(attachment).getroot()
    servo_joint = robot.find("joint[@name='servo_joint']")
    servo_joint.find("limit").set("upper", parts.attrib["servo_max_rad"])
    if "servo_pivot_z_m" in parts.attrib:
        origin = servo_joint.find("origin")
        x, y, _ = origin.attrib["xyz"].split()
        origin.set("xyz", f"{x} {y} {parts.attrib['servo_pivot_z_m']}")
    replacement = parts.find("arm_geometry")
    if replacement is not None:
        arm = robot.find("link[@name='servo_arm']")
        for element in list(arm):
            if element.tag in ("visual", "collision"):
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
    maximum = float(ET.parse(path).getroot().attrib["servo_max_rad"])
    actions = {"servo": dict(robot["actions"]["servo"], max_rad=maximum)}
    if equipment == "side_clamp":
        actions["clamp"] = {"kind": "position"}
    return actions
