import * as THREE from 'three'
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js'
import URDFLoader, { type URDFRobot } from 'urdf-loader'
import type { RobotInfo, State } from './protocol'

export function dispose(root: THREE.Object3D) {
  root.traverse((child) => {
    if (child instanceof THREE.Mesh || child instanceof THREE.Line) {
      child.geometry.dispose()
      for (const m of [child.material].flat()) m.dispose()
    }
  })
  root.removeFromParent()
}

export function pose(robot: URDFRobot, info: RobotInfo, state: State) {
  let changed = false
  function set(name: string, value: number) {
    if (robot.joints[name] && robot.joints[name].angle !== value) {
      robot.setJointValue(name, value)
      changed = true
    }
  }
  state.positions?.forEach((value, i) => set(info.joint_names[i], value))
  if (state.gripper !== null) {
    for (const joint of info.gripper_joints) {
      set(joint.name, joint.opened + (joint.closed - joint.opened) * state.gripper)
    }
  }
  state.hand?.forEach((value, i) => {
    const name = info.hand_names[i]
    const limit = robot.joints[name]?.limit
    if (limit) set(name, limit.lower + value * (limit.upper - limit.lower))
  })
  return changed
}

export function loadModel(id: string): Promise<URDFRobot> {
  return new Promise((resolve, reject) => {
    const manager = new THREE.LoadingManager()
    const loader = new URDFLoader(manager)
    const base = '/models/' + id + '/'
    let robot: URDFRobot
    // A custom model can only load resources from its own same-origin folder.
    manager.setURLModifier((path) => {
      const url = new URL(path, location.href)
      if (url.origin !== location.origin || !url.pathname.startsWith(base))
        throw Error('模型资源路径无效')
      return url.href
    })
    loader.packages = () => base.slice(0, -1)
    manager.onError = () => reject(Error('模型资源不可用'))
    manager.onLoad = () => robot && resolve(robot)
    loader.load(
      base + id + '.urdf',
      (model) => {
        robot = model
      },
      undefined,
      reject,
    )
  })
}

// Round the edges of the bundled schematic's primitives, preserving their extents.
// External URDFs keep their own geometry and materials.
function soften(mesh: THREE.Mesh) {
  if (mesh.geometry instanceof THREE.BoxGeometry) {
    mesh.geometry = new RoundedBoxGeometry(1, 1, 1, 2, 0.035)
  } else if (mesh.geometry instanceof THREE.CylinderGeometry) {
    const profile = [
      [0, -0.5],
      [0.97, -0.5],
      [0.99, -0.495],
      [1, -0.485],
      [1, 0.485],
      [0.99, 0.495],
      [0.97, 0.5],
      [0, 0.5],
    ]
    mesh.geometry = new THREE.LatheGeometry(
      profile.map(([x, y]) => new THREE.Vector2(x, y)),
      56,
    )
  }
}

export function prepare(model: URDFRobot, id: string) {
  if (id === 'ace_follower') {
    const colors = [0xdfe2e5, 0xb8c2cd, 0x49647d, 0xd5dce1, 0x70889c]
    colors.forEach((color, i) =>
      model.links['link_' + (i + 1)]?.children
        .filter((child) => 'isURDFVisual' in child)
        .forEach((visual) =>
          visual.traverse((obj) => {
            if (obj instanceof THREE.Mesh)
              obj.material = new THREE.MeshStandardMaterial({
                color,
                metalness: 0.26,
                roughness: 0.5,
              })
          }),
        ),
    )
  }
  const finishes: Record<string, number> = {
    shell: 0xc2c9d1,
    motor: 0x2d3a4b,
    accent: 0x166ade,
  }
  model.traverse((child) => {
    if (!(child instanceof THREE.Mesh)) return
    if (id === 'd1t_nano' && child.material.name in finishes) {
      soften(child)
      child.material = new THREE.MeshStandardMaterial({
        color: finishes[child.material.name],
        metalness: 0.43,
        roughness: 0.44,
      })
    }
    child.castShadow = true
  })
}

export function makeTarget(model: URDFRobot) {
  const target = model.clone()
  const ghost = new THREE.MeshBasicMaterial({
    color: 0xffb649,
    transparent: true,
    opacity: 0.3,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: 2,
    polygonOffsetUnits: 3,
    depthFunc: THREE.LessDepth,
  })
  target.traverse((obj) => {
    if (obj instanceof THREE.Mesh) {
      obj.material = ghost
      obj.castShadow = false
    }
  })
  target.visible = false
  return target
}
