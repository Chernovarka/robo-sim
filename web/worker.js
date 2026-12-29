import {loadPyodide} from './pyodide.mjs'
import init from './mujoco.js'

async function run({task, robot, code, seed, project}) {
  const [mj, py, zip] = await Promise.all([
    init(), loadPyodide(),
    fetch('./runtime.zip').then(r => r.arrayBuffer())
  ])
  let model, data, base, ticks = 0, panel = {}
  const fs = new mj.MjVFS()
  function frame() {
    const positions = data.geom_xpos.slice(), rotations = data.geom_xmat.slice()
    postMessage({time:data.time, positions, rotations, panel, robotPosition:data.xpos.slice(base*3,base*3+3),
                 robotRotation:data.xmat.slice(base*9,base*9+9)}, [positions.buffer, rotations.buffer])
  }
  self.physics = {
    update(json) {
      panel = JSON.parse(json)
      frame()
    },
    asset(name, bytes) { fs.addBuffer(name, bytes) },
    load(xml) {
      model = mj.MjModel.from_xml_string(xml, fs)
      data = this.data = new mj.MjData(model)
      const objects = []
      for (let i = 0; i < model.ngeom; i++) {
        const color = model.geom_rgba.slice(i*4, i*4+4)
        if (!color[3]) continue
        const type = model.geom_type[i], size = model.geom_size.slice(i*3, i*3+3)
        const obj = {i, color, type, size}
        if (type === 7) {
          const id = model.geom_dataid[i]
          const v = model.mesh_vertadr[id]*3, f = model.mesh_faceadr[id]*3
          obj.vertices = model.mesh_vert.slice(v, v+model.mesh_vertnum[id]*3)
          obj.faces = new Uint32Array(model.mesh_face.slice(f, f+model.mesh_facenum[id]*3))
        }
        objects.push(obj)
      }
      base = model.body("base_link").id
      postMessage({objects, lamps:task.variants[robot].leds ? this.lamps : []})
      return model
    },
    forward() {
      mj.mj_forward(model, data)
    },
    contacts() {
      const list = data.contact, result = []
      for (let i = 0; i < data.ncon; i++) {
        const c = list.get(i)
        result.push([c.geom[0], c.geom[1], c.dist, c.frame[2]])
        c.delete()
      }
      list.delete()
      return result
    },
    step(n) {
      for (let i = 0; i < n; i++) mj.mj_step(model, data)
      if (++ticks % 10 === 5) frame()
    }
  }
  let lines = 0
  py.setStdout({batched: line => { if (lines++ < 300) postMessage({log: line}) }})
  py.unpackArchive(zip, 'zip')
  if (project) {
    for (const [file,source] of Object.entries(project)) {
      if (!/^(?:[a-zA-Z_]\w*\/)*[a-zA-Z_]\w*\.py$/.test(file)) throw Error('Недопустимый путь '+file)
      const path = 'project/'+file
      py.FS.mkdirTree(path.slice(0,path.lastIndexOf('/')))
      py.FS.writeFile(path,source)
    }
  } else py.FS.writeFile('main.py', code)
  py.globals.set('args', ['train', '--engine','mujoco','--drive-model','rigid','--program',...(project ? ['project/main.py','--pico'] : ['main.py']),
    '--task',task.id,'--duration',String(task.variants[robot].duration),'--seed',String(seed),
    '--robot-config','catalog/robots/'+robot+'.json','--scene-config',task.path+'/../../arena.json',
    '--task-config',task.path+'/task.json','--output','result.json'])
  const result = py.runPython(`
import sys, json
sys.path[:0] = ['.', 'scripts/robot_demo']
sys.argv = args.to_py()
import train
train.print = lambda *args: None
from js import physics
from pyodide.ffi import to_js
physics.lamps = to_js(train.LED_POSITIONS)
record = train.make_record
def capture(*args):
    sample = record(*args)
    physics.update(json.dumps(dict(display=sample["display"], leds=sample["command"]["leds"],
                                   pwm=sample["command"].get("pwm"), readings=sample["observation"])))
    return sample
train.make_record = capture

def execute():
    try:
        train.main()
    except Exception as error:
        import traceback
        from pathlib import Path
        root = Path('project').resolve() if '--pico' in sys.argv else Path.cwd()
        lines = []
        for frame in traceback.extract_tb(error.__traceback__):
            path = Path(frame.filename).resolve()
            if path == root / 'main.py' or ('--pico' in sys.argv and path.is_relative_to(root)):
                lines.append(f'{path.relative_to(root)}, строка {frame.lineno} · {frame.name}')
                if frame.line:
                    lines.append('    ' + frame.line)
        if not lines and not isinstance(error, SyntaxError):
            raise
        lines.append(''.join(traceback.format_exception_only(error)).strip())
        return dict(error=chr(10).join(lines).replace(str(root) + '/', ''))
    report = json.load(open('result.json'))
    return dict(grade=report["grade"])

json.dumps(execute())
`)
  postMessage(JSON.parse(result))
}
onmessage = e => run(e.data).catch(error => postMessage({error:String(error.stack || error)}))
