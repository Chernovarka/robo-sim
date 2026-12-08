from pathlib import Path
from xml.etree import ElementTree as ET


def values(raw, count):
    result = [float(value) for value in raw.split()]
    if len(result) != count:
        raise ValueError(f"Expected {count} numbers, got {raw}")
    return result


def set_origin(source, target):
    origin = source.find("origin")
    if origin is not None:
        target.set("pos", origin.get("xyz", "0 0 0"))
        if "rpy" in origin.attrib:
            target.set("euler", origin.attrib["rpy"])


def insert_inertia(source, target):
    node = source.find("inertial")
    if node is None:
        raise ValueError(f"Missing inertial parameters for {source.get('name')}")
    mass = node.find("mass")
    tensor = node.find("inertia")
    if mass is None or tensor is None:
        raise ValueError(f"Incomplete inertial parameters for {source.get('name')}")
    origin = node.find("origin")
    angles = values(origin.get("rpy", "0 0 0"), 3) if origin is not None else [0.0] * 3
    if any(abs(angle) > 1e-12 for angle in angles):
        raise ValueError("Rotated inertia axes are unsupported in this prototype")
    element = ET.SubElement(
        target, "inertial", mass=mass.attrib["value"],
        pos=origin.get("xyz", "0 0 0") if origin is not None else "0 0 0",
    )
    element.set("fullinertia", " ".join(tensor.attrib[name] for name in (
        "ixx", "iyy", "izz", "ixy", "ixz", "iyz"
    )))


def insert_shapes(source, target, shape_type, materials, assets_node=None):
    elements = source.findall(shape_type)
    if shape_type == "collision" and not elements:
        raise ValueError(f"Missing collision geometry for {source.get('name')}")
    name = source.attrib["name"]
    for index, entry in enumerate(elements):
        geometry = entry.find("geometry")
        if geometry is None or len(geometry) != 1:
            raise ValueError(f"Invalid {shape_type} geometry for {name}")
        shape = geometry[0]
        geom = ET.SubElement(target, "geom", {
            "name": f"{name}_{shape_type}_{index}",
            "mass": "0",
        })
        set_origin(entry, geom)
        if shape.tag == "box":
            geom.set("type", "box")
            geom.set("size", " ".join(str(value / 2) for value in values(shape.attrib["size"], 3)))
        elif shape.tag == "mesh":
            if shape_type != "visual":
                raise ValueError("Collision meshes are unsupported; use simple collision primitives")
            mesh_file = Path(shape.attrib["filename"]).name
            geom.set("type", "mesh")
            geom.set("mesh", f"visual_{Path(mesh_file).stem}")
            if assets_node is None:
                raise ValueError("MJCF assets section was not initialized")
            if not any(item.get("name") == f"visual_{Path(mesh_file).stem}" for item in assets_node.findall("mesh")):
                ET.SubElement(assets_node, "mesh", name=f"visual_{Path(mesh_file).stem}",
                              file=mesh_file, scale=shape.get("scale", "1 1 1"))
        elif shape.tag == "sphere":
            geom.set("type", "sphere")
            geom.set("size", shape.attrib["radius"])
        elif shape.tag == "cylinder":
            geom.set("type", "cylinder")
            geom.set("size", f"{shape.attrib['radius']} {float(shape.attrib['length']) / 2}")
        else:
            raise ValueError(f"Unsupported {shape_type} geometry: {shape.tag}")
        if shape_type == "visual":
            geom.set("contype", "0")
            geom.set("conaffinity", "0")
            geom.set("group", "1")
            material = entry.find("material")
            color = None
            if material is not None:
                inline_color = material.find("color")
                if inline_color is not None:
                    color = inline_color.get("rgba")
                else:
                    color = materials.get(material.get("name"))
            geom.set("rgba", color or "0.65 0.65 0.65 1")
        else:
            geom.set("rgba", "0 0 0 0")
            geom.set("group", "3")
            if name.endswith("wheel"):
                geom.set("friction", "1.8 0.005 0.001")
            elif "support" in name:
                geom.set("priority", "1")
                geom.set("friction", "0.02 0.001 0.001")
            else:
                geom.set("friction", "0.8 0.005 0.001")


def insert_robot(urdf_path, worldbody, actuators, initial_height=0.105, assets_node=None):
    robot = ET.parse(urdf_path).getroot()
    if robot.tag != "robot":
        raise ValueError("Expected a URDF robot")
    links = {link.attrib["name"]: link for link in robot.findall("link")}
    materials = {material.get("name"): material.find("color").get("rgba")
                 for material in robot.findall("material") if material.find("color") is not None}
    children = {}
    child_names = set()
    for joint in robot.findall("joint"):
        parent = joint.find("parent").attrib["link"]
        child = joint.find("child").attrib["link"]
        children.setdefault(parent, []).append(joint)
        child_names.add(child)
    root_names = set(links) - child_names
    if len(root_names) != 1:
        raise ValueError("Robot must have exactly one root link")
    root_name = next(iter(root_names))
    root_body = ET.SubElement(worldbody, "body", name=root_name, pos=f"0 0 {initial_height}")
    ET.SubElement(root_body, "freejoint", name="base_freejoint")

    def populate(link_name, body):
        insert_inertia(links[link_name], body)
        insert_shapes(links[link_name], body, "collision", materials, assets_node)
        insert_shapes(links[link_name], body, "visual", materials, assets_node)
        for joint in children.get(link_name, []):
            child_name = joint.find("child").attrib["link"]
            child_body = ET.SubElement(body, "body", name=child_name)
            set_origin(joint, child_body)
            joint_type = joint.attrib["type"]
            if joint_type in ("continuous", "revolute", "prismatic"):
                axis = joint.find("axis")
                attributes = {
                    "name": joint.attrib["name"],
                    "type": "slide" if joint_type == "prismatic" else "hinge",
                    "axis": axis.get("xyz", "1 0 0") if axis is not None else "1 0 0",
                    "damping": "25" if joint_type == "prismatic" else "0.003",
                }
                if joint_type in ("revolute", "prismatic"):
                    limit = joint.find("limit")
                    if limit is None:
                        raise ValueError(f"Missing joint limits on {joint.attrib['name']}")
                    attributes["limited"] = "true"
                    attributes["range"] = f"{limit.attrib['lower']} {limit.attrib['upper']}"
                ET.SubElement(child_body, "joint", attributes)
            elif joint_type != "fixed":
                raise ValueError(f"Unsupported joint type {joint_type}")
            populate(child_name, child_body)

    populate(root_name, root_body)
    for name in ("left_wheel_joint", "right_wheel_joint"):
        ET.SubElement(actuators, "velocity", {
            "name": name.replace("_joint", "_motor"),
            "joint": name,
            "kv": "0.12",
            "ctrllimited": "true",
            "ctrlrange": "-10 10",
            "forcelimited": "true",
            "forcerange": "-2.5 2.5",
        })
    if "lift_joint" in {joint.get("name") for joint in robot.findall("joint")}:
        ET.SubElement(actuators, "position", {
        "name": "lift_motor",
        "joint": "lift_joint",
        "kp": "350",
        "kv": "40",
        "ctrllimited": "true",
        "ctrlrange": "0 0.16",
        "forcelimited": "true",
        "forcerange": "-40 40",
        })
    if "servo_joint" in {joint.get("name") for joint in robot.findall("joint")}:
        ET.SubElement(actuators, "position", {
            "name": "servo_motor",
            "joint": "servo_joint",
            "kp": "18",
            "kv": "0.10",
            "ctrllimited": "true",
            "ctrlrange": "-1 1",
            "forcelimited": "true",
            "forcerange": "-1.5 1.5",
        })
    if robot.find("joint[@name='clamp_joint']") is not None:
        ET.SubElement(actuators, "position", name="clamp_motor", joint="clamp_joint",
                      kp="1100", kv="4", ctrlrange="0 .035", forcerange="-6 6")
    return root_name


def make_world(urdf_path, initial_height=0.105):
    root = ET.Element("mujoco", model=ET.parse(urdf_path).getroot().get("name", "robosim"))
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(root, "option", timestep="0.005", gravity="0 0 -9.81", integrator="implicitfast", iterations="80")
    assets_node = ET.SubElement(root, "asset")
    worldbody = ET.SubElement(root, "worldbody")
    ET.SubElement(worldbody, "light", name="sun", pos="0 0 4", dir="0 0 -1")
    ET.SubElement(worldbody, "geom", name="floor", type="box", pos="0 0 -0.05",
                  size="3 3 0.05", friction="1.0 0.005 0.001", rgba="0.88 0.89 0.91 1")
    for name, position, dimensions in (
        ("wall_north", "0 3.03 0.09", "3.06 0.03 0.09"),
        ("wall_south", "0 -3.03 0.09", "3.06 0.03 0.09"),
        ("wall_east", "3.03 0 0.09", "0.03 3.06 0.09"),
        ("wall_west", "-3.03 0 0.09", "0.03 3.06 0.09"),
    ):
        ET.SubElement(worldbody, "geom", name=name, type="box", pos=position,
                      size=dimensions, rgba="0.38 0.40 0.45 1")
    for name, position, dimensions, color in (
        ("blue_zone", "1.9 1.6 0.001", "0.30 0.30 0.001", "0.18 0.45 0.86 1"),
        ("green_zone", "-1.9 1.6 0.001", "0.30 0.30 0.001", "0.18 0.69 0.39 1"),
        ("yellow_zone", "0 -1.9 0.001", "0.30 0.30 0.001", "0.95 0.74 0.16 1"),
        ("center_line", "0 0 0.001", "2.7 0.04 0.001", "0.52 0.57 0.61 1"),
    ):
        ET.SubElement(worldbody, "geom", name=name, type="box", pos=position,
                      size=dimensions, rgba=color, contype="0", conaffinity="0")
    actuators = ET.SubElement(root, "actuator")
    insert_robot(Path(urdf_path), worldbody, actuators, initial_height, assets_node)
    return ET.tostring(root, encoding="unicode")


def mesh_assets_from_urdf(urdf_path):
    urdf_path = Path(urdf_path).resolve()
    root = ET.parse(urdf_path).getroot()
    assets = {}
    for entry in root.findall(".//visual/geometry/mesh"):
        location = (urdf_path.parent / entry.attrib["filename"]).resolve()
        if not location.is_file():
            raise FileNotFoundError(f"Missing robot mesh: {location}")
        name = location.name
        if name in assets and assets[name] != location.read_bytes():
            raise ValueError(f"Duplicate mesh filename with different contents: {name}")
        assets[name] = location.read_bytes()
    return assets
