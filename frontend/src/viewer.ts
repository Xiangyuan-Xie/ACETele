import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { ViewportGizmo } from 'three-viewport-gizmo'
import type { URDFRobot } from 'urdf-loader'
import { dispose, loadModel, prepare, makeTarget, pose } from './model'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { Annotations } from './annotations'
import type { Axis, Channel, Feedback } from './protocol'

function makeGrid() {
  const material = new THREE.ShaderMaterial({
    transparent: true,
    depthWrite: false,
    side: THREE.DoubleSide,
    vertexShader: `
      varying vec2 xy;
      void main(){
        xy=position.xy;
        gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);
      }`,
    fragmentShader: `
      varying vec2 xy;
      float grid(vec2 p) {
        vec2 d=abs(fract(p-.5)-.5)/max(fwidth(p),vec2(.0001));
        return 1.-min(1.,min(d.x,d.y));
      }
      void main(){
        float fade=1.-smoothstep(.10,.63,length(xy));
        float line=grid(xy*20.)*.20+grid(xy*4.)*.12;
        gl_FragColor=vec4(.46,.54,.64,fade*line);
      }`,
  })
  return new THREE.Mesh(new THREE.PlaneGeometry(4, 4), material)
}

export class Viewer {
  private scene = new THREE.Scene()
  private camera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.001, 100)
  private renderer = new THREE.WebGLRenderer({
    alpha: true,
    antialias: devicePixelRatio < 1.5,
    powerPreference: 'low-power',
  })
  private annotations: Annotations
  private extent = new THREE.Vector2(1, 1)
  private lighting: THREE.WebGLRenderTarget
  private orbit: OrbitControls
  private gizmo: ViewportGizmo
  private size: ResizeObserver
  private grid = makeGrid()
  private floor = new THREE.Mesh(
    new THREE.PlaneGeometry(4, 4),
    new THREE.ShadowMaterial({ opacity: 0.19 }),
  )
  private actual?: URDFRobot
  private target?: URDFRobot
  private feedback?: Feedback
  private axes = new THREE.Group()
  private tcp = new THREE.AxesHelper(0.065)
  private overlay = false
  private id?: string
  private preview = true
  private loading = 0
  private frame = 0
  private light = new THREE.DirectionalLight(0xfffbf6, 1.9)

  constructor(
    private root: HTMLElement,
    private label: HTMLElement,
    private ready: (value: boolean) => void,
  ) {
    this.camera.up.set(0, 0, 1)
    this.camera.position.set(0.8, -1, 0.6)
    const layer = document.createElement('canvas')
    layer.className = 'annotations'
    layer.setAttribute('aria-hidden', 'true')
    this.annotations = new Annotations(layer)
    this.root.append(this.renderer.domElement, layer)
    this.axes.visible = false
    const environment = new RoomEnvironment()
    const generator = new THREE.PMREMGenerator(this.renderer)
    this.lighting = generator.fromScene(environment, 0.02, 0.1, 100, { size: 64 })
    environment.dispose()
    generator.dispose()
    this.scene.environment = this.lighting.texture
    this.scene.environmentRotation.x = Math.PI / 2
    this.scene.environmentIntensity = 0.72
    this.renderer.toneMapping = THREE.NeutralToneMapping
    this.renderer.toneMappingExposure = 0.88
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
    this.renderer.shadowMap.enabled = true
    this.renderer.shadowMap.type = THREE.VSMShadowMap
    this.orbit = new OrbitControls(this.camera, this.renderer.domElement)
    this.orbit.listenToKeyEvents(this.root)
    this.orbit.minZoom = 0.2
    this.orbit.maxZoom = 12
    this.orbit.addEventListener('change', () => this.render())
    this.gizmo = new ViewportGizmo(this.camera, this.renderer, {
      container: root,
      id: 'orientation',
      size: 94,
      resolution: 128,
      placement: 'bottom-left',
      offset: { left: 16, bottom: 12 },
      background: { enabled: false },
      lineWidth: 2,
      x: { color: 0xd94744, label: 'X', labelColor: 0xffffff, scale: 0.55 },
      y: { color: 0x178467, label: 'Y', labelColor: 0xffffff, scale: 0.55 },
      z: { color: 0x245ec1, label: 'Z', labelColor: 0xffffff, scale: 0.55 },
      nx: { enabled: false },
      ny: { enabled: false },
      nz: { enabled: false },
    }).attachControls(this.orbit)
    this.gizmo.enabled = false
    this.floor.receiveShadow = true
    this.light.position.set(-0.52, -1.52, 1.85)
    this.light.castShadow = true
    this.light.shadow.mapSize.set(512, 512)
    this.light.shadow.radius = 10
    this.light.shadow.blurSamples = 9
    Object.assign(this.light.shadow.camera, {
      near: 0.03,
      far: 8,
      left: -1,
      right: 1,
      bottom: -1,
      top: 1,
    })
    this.light.shadow.camera.updateProjectionMatrix()
    this.light.shadow.normalBias = 0.001
    const rim = new THREE.DirectionalLight(0xd3e5ff, 1.15)
    rim.position.set(1, 1, 0.6)
    const fill = new THREE.HemisphereLight(0xf5faff, 0x8e9eb4, 0.95)
    fill.position.set(0, 0, 1)
    const base = new THREE.AxesHelper(0.08)
    for (const axes of [this.tcp, base]) {
      axes.setColors(0xff7474, 0x91d784, 0x69acff)
      axes.renderOrder = 10
      const material = axes.material as THREE.Material
      material.depthTest = false
      material.transparent = true
    }
    this.axes.add(base, this.tcp)
    this.scene.add(this.grid, this.axes, this.floor, this.light, fill, rim)
    this.size = new ResizeObserver(() => {
      const width = this.root.clientWidth,
        height = this.root.clientHeight
      if (!width || !height) return
      this.renderer.setSize(width, height, false)
      this.annotations.resize(width, height, this.renderer.getPixelRatio())
      this.updateFrustum()
      this.gizmo.domUpdate()
      this.render()
    })
    this.size.observe(root)
  }

  dispose() {
    this.loading++
    cancelAnimationFrame(this.frame)
    this.size.disconnect()
    this.orbit.dispose()
    this.gizmo.dispose()
    dispose(this.scene)
    this.lighting.dispose()
    this.light.shadow.dispose()
    this.renderer.dispose()
    this.root.replaceChildren()
  }

  resetPreview() {
    if (this.preview && this.id) return
    this.feedback = undefined
    this.preview = true
    this.setModel('ace_follower')
  }

  private render() {
    if (this.frame) return
    this.frame = requestAnimationFrame(() => {
      this.frame = 0
      this.renderer.render(this.scene, this.camera)
      this.gizmo.render()
      this.annotations.draw(this.camera, this.actual, this.feedback?.info)
    })
  }

  private async setModel(id: string) {
    const load = ++this.loading
    this.id = id
    if (this.actual) dispose(this.actual)
    if (this.target) dispose(this.target)
    this.actual = this.target = undefined
    this.tcp.visible = false
    this.label.hidden = false
    this.label.textContent = '正在加载三维模型…'
    this.ready(false)
    this.render()
    try {
      if (!/^[a-zA-Z0-9_-]+$/.test(id)) throw Error('缺少 URDF')
      const model = await loadModel(id)
      if (this.loading !== load) {
        dispose(model)
        return
      }
      if (!model.joints || new THREE.Box3().setFromObject(model).isEmpty())
        throw Error('缺少模型几何体')
      prepare(model, id)
      const target = makeTarget(model)
      this.scene.add(model, target)
      this.actual = model
      this.target = target
      this.label.hidden = true
      this.ready(true)
      if (this.feedback) this.update(this.feedback)
      else
        model.setJointValues({
          joint_1: 0.9,
          joint_2: 1.55,
          joint_3: 0.33,
          joint_4: 0,
          joint_5: -0.3,
        })
      this.fit()
    } catch {
      if (this.loading !== load) return
      this.label.textContent = id
        ? '三维模型加载失败。仍可查看设备读数。'
        : '当前机器人未配置三维模型。'
    }
  }

  mark(selected?: Channel | Axis) {
    this.annotations.selection = selected
    if (!this.frame) this.annotations.draw(this.camera, this.actual, this.feedback?.info)
  }

  private updateFrustum() {
    const aspect = this.root.clientWidth / Math.max(1, this.root.clientHeight)
    if (!aspect) return
    const height = Math.max(this.extent.y / 0.72, this.extent.x / (aspect * 0.73))
    this.camera.top = height / 2
    this.camera.bottom = -height / 2
    this.camera.right = (height * aspect) / 2
    this.camera.left = -this.camera.right
    this.camera.updateProjectionMatrix()
  }

  fit() {
    if (!this.actual) return
    const bounds = new THREE.Box3().setFromObject(this.actual, true)
    const center = bounds.getCenter(new THREE.Vector3())
    const direction = new THREE.Vector3(0.57, -1, 0.53).normalize()
    const distance = Math.max(3, bounds.getSize(new THREE.Vector3()).length() * 2)
    this.camera.position.copy(center).addScaledVector(direction, distance)
    this.camera.lookAt(center)
    this.camera.updateMatrixWorld()
    // Fit the projected bounds, preserving the operator's orbit when panels resize.
    const box = new THREE.Box3()
    const matrix = new THREE.Matrix4()
    const point = new THREE.Vector3()
    this.actual.traverse((object) => {
      if (!(object instanceof THREE.Mesh)) return
      const positions = object.geometry.getAttribute('position')
      matrix.multiplyMatrices(this.camera.matrixWorldInverse, object.matrixWorld)
      for (let i = 0; i < positions.count; i++)
        box.expandByPoint(point.fromBufferAttribute(positions, i).applyMatrix4(matrix))
    })
    this.extent.set(Math.max(0.05, box.max.x - box.min.x), Math.max(0.05, box.max.y - box.min.y))
    const offset = box.getCenter(point)
    offset.z = 0
    offset.y -= this.extent.y * 0.016
    center.add(offset.applyQuaternion(this.camera.quaternion))
    this.orbit.target.copy(center)
    this.camera.position.copy(center).addScaledVector(direction, distance)
    this.camera.zoom = 1
    this.updateFrustum()
    this.grid.position.z = Math.min(0, bounds.min.z) - 0.002
    this.floor.position.z = this.grid.position.z - 0.0001
    this.orbit.update()
    this.render()
  }

  showAxes(value: boolean) {
    this.axes.visible = value
    this.render()
  }

  showGrid(value: boolean) {
    this.grid.visible = value
    this.render()
  }

  showTarget(value: boolean) {
    this.overlay = value
    if (this.feedback) this.update(this.feedback)
    this.render()
  }

  update(feedback: Feedback) {
    this.feedback = feedback
    const { info, state, target } = feedback
    if (this.id !== info.model_id) {
      this.preview = false
      this.setModel(info.model_id)
      return
    }
    if (!this.actual || !this.target) return
    if (info.joint_names.some((name) => !this.actual!.joints[name])) {
      this.label.hidden = false
      this.label.textContent = '模型与设备的关节名称不一致，无法显示当前姿态。'
      this.ready(false)
      this.actual.visible = this.target.visible = this.tcp.visible = false
      this.render()
      return
    }
    const restored = !this.actual.visible
    if (restored) this.ready(true)
    this.actual.visible = true
    this.label.hidden = true
    let changed = pose(this.actual, info, state) || restored
    const tool = this.actual.links[info.tool_frame]
    this.tcp.visible = !!tool
    if (tool) {
      tool.getWorldPosition(this.tcp.position)
      tool.getWorldQuaternion(this.tcp.quaternion)
    }
    const show =
      !!target && this.overlay && (!!target.positions || target.gripper !== null || !!target.hand)
    if (this.target.visible !== show) changed = true
    this.target.visible = show
    if (show) {
      changed =
        pose(this.target, info, {
          ...target,
          positions: target.positions ?? state.positions,
          gripper: target.gripper ?? state.gripper,
          hand: target.hand ?? state.hand,
        }) || changed
    }
    if (this.preview) {
      this.preview = false
      this.fit()
    }
    if (changed) this.render()
  }
}
