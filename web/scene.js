import * as T from 'three'
import {OrbitControls} from './jsm/controls/OrbitControls.js'

const canvas = document.querySelector('canvas')
const renderer = new T.WebGLRenderer({canvas, antialias:true, alpha:true})
renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
const scene = new T.Scene()
const camera = new T.PerspectiveCamera(44, 1, .005, 80)
camera.up.set(0,0,1)
const orbit = new OrbitControls(camera, canvas)
orbit.maxPolarAngle = Math.PI*.49
const sun = new T.DirectionalLight(0xfff6e4, 2.1)
sun.position.set(-2,-3,6)
scene.add(sun, new T.HemisphereLight(0xffffff,0xbfccea,1.9))
const group = new T.Group()
scene.add(group)
const render = () => renderer.render(scene,camera)
orbit.addEventListener('change', render)
new ResizeObserver(() => {
  const {clientWidth:w, clientHeight:h} = canvas
  renderer.setSize(w,h,false)
  camera.aspect = w/h
  camera.updateProjectionMatrix()
  render()
}).observe(canvas)

function geometry({type, size:[x,y,z], vertices, faces}) {
  if (vertices) {
    const mesh = new T.BufferGeometry()
    mesh.setAttribute('position',new T.BufferAttribute(vertices,3))
    mesh.setIndex(new T.BufferAttribute(faces,1))
    mesh.computeVertexNormals()
    return mesh
  }
  if (type === 5) return new T.CylinderGeometry(x,x,2*y,36).rotateX(Math.PI/2)
  if (type === 3) return new T.CapsuleGeometry(x,2*y).rotateX(Math.PI/2)
  if (type === 2) return new T.SphereGeometry(x)
  return new T.BoxGeometry(2*x,2*y,2*z)
}

let first
export function load(objects,reset) {
  first = reset || !group.children.length
  for (const mesh of group.children) {
    mesh.geometry.dispose()
    mesh.material.dispose()
  }
  group.clear()
  for (const obj of objects) {
    const color = new T.Color().fromArray(obj.color).convertSRGBToLinear()
    const mesh = new T.Mesh(geometry(obj),new T.MeshStandardMaterial({
      color, transparent:obj.color[3]<1, opacity:obj.color[3], roughness:.72
    }))
    mesh.matrixAutoUpdate = false
    mesh.userData.index = obj.i
    group.add(mesh)
  }
}
export function home() {
  const box = new T.Box3().setFromObject(group)
  if (box.isEmpty()) return
  const span = box.getSize(new T.Vector3())
  box.getCenter(orbit.target)
  const distance = Math.max(span.x/camera.aspect,span.y)*1.66
  camera.position.copy(orbit.target).addScaledVector(new T.Vector3(.15,-.64,.76),distance)
  orbit.update()
}
export function draw({positions:p,rotations:r}) {
  for (const mesh of group.children) {
    const i = mesh.userData.index, a = i*3, b = i*9
    mesh.matrix.set(r[b],r[b+1],r[b+2],p[a],r[b+3],r[b+4],r[b+5],p[a+1],
                    r[b+6],r[b+7],r[b+8],p[a+2],0,0,0,1)
    mesh.matrixWorldNeedsUpdate = true
  }
  if (first) home()
  first = false
  render()
}
