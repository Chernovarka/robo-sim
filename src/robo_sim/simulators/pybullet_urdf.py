from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET


def split_materials(robot):
    # В окне Bullet все детали одного звена получают цвет последней детали.
    palette = {m.get("name"): m.find("color") for m in robot.findall("material")}
    for link in robot.findall("link"):
        groups = {}
        for visual in link.findall("visual"):
            material = visual.find("material")
            color = visual.find("material/color")
            if color is None and material is not None:
                color = palette.get(material.get("name"))
            rgba = tuple(map(float, color.get("rgba").split())) if color is not None else None
            groups.setdefault(rgba, []).append(visual)

        parent = link.get("name")
        for index, visuals in enumerate(list(groups.values())[1:], 1):
            name = f"{parent}_material_{index}"
            child = ET.SubElement(robot, "link", name=name)
            inertia = ET.SubElement(child, "inertial")
            ET.SubElement(inertia, "mass", value="0")
            ET.SubElement(inertia, "inertia", ixx="0", iyy="0", izz="0", ixy="0", ixz="0", iyz="0")
            for visual in visuals:
                link.remove(visual)
                child.append(visual)
            joint = ET.SubElement(robot, "joint", type="fixed", name=f"{name}_joint")
            ET.SubElement(joint, "parent", link=parent)
            ET.SubElement(joint, "child", link=name)


def load_robot(physics, path, position, rotation, fixed=False):
    path = Path(path).resolve()
    robot = ET.parse(path)
    for mesh in robot.findall(".//mesh"):
        mesh.set("filename", str((path.parent / mesh.get("filename")).resolve()))
    split_materials(robot.getroot())
    with TemporaryDirectory() as directory:
        model = Path(directory) / path.name
        robot.write(model, encoding="utf-8")
        return physics.loadURDF(str(model), position, rotation, useFixedBase=fixed,
                                flags=physics.URDF_USE_INERTIA_FROM_FILE)
