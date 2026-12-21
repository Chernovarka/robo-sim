from types import SimpleNamespace
from js import physics
from pyodide.ffi import to_js


class Rows:
    def __init__(self, data, field, width):
        self.data, self.field, self.width = data, field, width

    def __getitem__(self, key):
        index, column = key if isinstance(key, tuple) else (key, None)
        offset = index * self.width
        values = getattr(self.data, self.field).subarray(offset, offset + self.width).to_py().tolist()
        if column is not None:
            return Vector(values[column]) if isinstance(column, slice) else values[column]
        return Vector(values)

    def __setitem__(self, key, values):
        getattr(self.data, self.field).set(to_js(values), key[0] * self.width)


class Vector(list):
    def __abs__(self):
        return map(abs, self)

    def reshape(self, rows, columns):
        return {(i, j): self[i * columns + j] for i in range(rows) for j in range(columns)}


class MjModel:
    @classmethod
    def from_xml_string(cls, xml, assets):
        for name, content in assets.items():
            physics.asset(name, to_js(content))
        model = physics.load(xml)
        return SimpleNamespace(vis=SimpleNamespace(global_=SimpleNamespace()), opt=model.opt,
                               joint=model.jnt, geom=model.geom, body=model.body, actuator=model.actuator,
                               ngeom=model.ngeom, jnt_qposadr=model.jnt_qposadr, jnt_dofadr=model.jnt_dofadr,
                               body_mocapid=model.body_mocapid)


class Positions:
    def __getitem__(self, index):
        return physics.data.qpos[index]

    def __setitem__(self, key, values):
        physics.data.qpos.set(to_js(values), key.start)


class MjData:
    def __init__(self, model):
        self.raw = physics.data
        self.qpos = Positions()
        for field, width in (("xpos", 3), ("xmat", 9), ("geom_xmat", 9), ("mocap_pos", 3)):
            setattr(self, field, Rows(self.raw, field, width))

    def __getattr__(self, key):
        return getattr(self.raw, key)

    @property
    def contact(self):
        return [SimpleNamespace(geom=(a, b), dist=d, frame=(0, 0, z))
                for a, b, d, z in physics.contacts().to_py()]


def mj_forward(model, data):
    physics.forward()


def mj_step(model, data, nstep):
    physics.step(nstep)
