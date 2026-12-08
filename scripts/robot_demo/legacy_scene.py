import pybullet as p


def make_box(half_extents, position, color, collision=True, friction=1.0):
    shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents) if collision else -1
    visual = p.createVisualShape(p.GEOM_BOX, halfExtents=half_extents, rgbaColor=color)
    body = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=shape,
                             baseVisualShapeIndex=visual, basePosition=position)
    if collision:
        p.changeDynamics(body, -1, lateralFriction=friction)
    return body


def make_world(decorations=True):
    make_box([3, 3, 0.05], [0, 0, -0.05], [0.88, 0.89, 0.91, 1])
    for position, size in (
        ([0, 3.03, 0.09], [3.06, 0.03, 0.09]),
        ([0, -3.03, 0.09], [3.06, 0.03, 0.09]),
        ([3.03, 0, 0.09], [0.03, 3.06, 0.09]),
        ([-3.03, 0, 0.09], [0.03, 3.06, 0.09]),
    ):
        make_box(size, position, [0.38, 0.40, 0.45, 1])
    if not decorations:
        return
    for position, size, color in (
        ([1.9, 1.6, 0.001], [0.30, 0.30, 0.001], [0.18, 0.45, 0.86, 1]),
        ([-1.9, 1.6, 0.001], [0.30, 0.30, 0.001], [0.18, 0.69, 0.39, 1]),
        ([0, -1.9, 0.001], [0.30, 0.30, 0.001], [0.95, 0.74, 0.16, 1]),
        ([0, 0, 0.001], [2.7, 0.04, 0.001], [0.52, 0.57, 0.61, 1]),
    ):
        make_box(size, position, color, collision=False)

