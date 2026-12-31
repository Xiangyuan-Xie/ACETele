import { Box3, OrthographicCamera, Vector2, Vector3 } from 'three'
import type { URDFRobot } from 'urdf-loader'
import type { Axis, Channel, RobotInfo } from './protocol'
import { axisLabel, coordinates } from './measurements'

const blue = '#1559d7'

// Markers are projected from the loaded URDF on every pose or camera change.
// They never modify the measured pose or participate in hit testing.
export class Annotations {
  private ctx: CanvasRenderingContext2D
  private width = 0
  private height = 0
  private cleared = true
  selection?: Channel | Axis
  constructor(canvas: HTMLCanvasElement) {
    // Keep this small, transparent overlay CPU-backed. A composited GPU canvas
    // can retain the previous marker after clearRect on some WebGL drivers.
    this.ctx = canvas.getContext('2d', { willReadFrequently: true })!
  }

  resize(width: number, height: number, ratio: number) {
    this.width = width
    this.height = height
    this.ctx.canvas.width = width * ratio
    this.ctx.canvas.height = height * ratio
    this.ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
  }

  draw(camera: OrthographicCamera, model?: URDFRobot, info?: RobotInfo) {
    const ctx = this.ctx
    if (!this.cleared) ctx.clearRect(0, 0, this.width, this.height)
    this.cleared = true
    const selected = this.selection
    if (!selected || !model?.visible || !info) return
    const { axis, space } = selected
    const origin = new Vector3()
    if (space === 'gripper') {
      const bounds = new Box3()
      for (const { name } of info.gripper_joints) {
        if (model.joints[name]) bounds.expandByObject(model.joints[name])
      }
      if (bounds.isEmpty()) return
      bounds.getCenter(origin)
    } else {
      const node = space === 'ee_pose' ? model.links[info.tool_frame] : model.joints[axis]
      if (!node) return
      node.getWorldPosition(origin)
    }
    origin.project(camera)
    if (Math.abs(origin.x) > 1 || Math.abs(origin.y) > 1) return
    this.cleared = false
    const x = ((1 + origin.x) * this.width) / 2,
      y = ((1 - origin.y) * this.height) / 2
    const scale = Math.min(1, Math.max(0.35, Math.min(this.width / 850, this.height / 700)))
    ctx.save()
    ctx.translate(x, y)
    ctx.lineJoin = ctx.lineCap = 'round'
    const text = (name: string, dx: number, dy: number) => {
      const size = scale < 0.7 ? 12 : 15
      ctx.font = '600 ' + size + 'px Inter, sans-serif'
      const w = Math.min(this.width * 0.4, ctx.measureText(name).width + size * 1.75)
      const h = size * 2
      const left = Math.max(6 - x, Math.min(dx - w / 2, this.width - x - w - 6))
      const top = Math.max(6 - y, Math.min(dy - h / 2, this.height - y - h - 6))
      ctx.beginPath()
      ctx.roundRect(left, top, w, h, 5)
      ctx.fillStyle = blue
      ctx.fill()
      ctx.textAlign = 'center'
      ctx.textBaseline = 'middle'
      ctx.fillStyle = '#fff'
      ctx.fillText(name, left + w / 2, top + h / 2, w - 10)
    }

    if (space === 'ee_pose' && 'direction' in selected) {
      const i = coordinates.indexOf(axis)
      const sign = Math.sign(selected.direction)
      const inverse = camera.quaternion.clone().invert()
      const basis = [new Vector3(1, 0, 0), new Vector3(0, 1, 0), new Vector3(0, 0, 1)].map((v) => {
        v.applyQuaternion(inverse)
        return new Vector2(v.x, -v.y)
      })
      const a = basis[i % 3].clone().multiplyScalar(sign * scale)
      let endpoint: Vector2, tangent: Vector2
      ctx.beginPath()
      if (i < 3) {
        const d = Math.min(
          190,
          (a.x > 0 ? this.width - x - 54 : x - 54) / Math.abs(a.x || 1e-6),
          (a.y > 0 ? this.height - y - 40 : y - 40) / Math.abs(a.y || 1e-6),
        )
        endpoint = a.clone().multiplyScalar(Math.max(0, d))
        tangent = a
        ctx.moveTo(0, 0)
        ctx.lineTo(endpoint.x, endpoint.y)
      } else {
        ctx.moveTo(-80 * a.x, -80 * a.y)
        ctx.lineTo(110 * a.x, 110 * a.y)
        ctx.setLineDash([5, 5])
        this.stroke(1.6)
        ctx.setLineDash([])
        const u = basis[(i + 1) % 3],
          v = basis[(i + 2) % 3]
        const point = (t: number) =>
          u
            .clone()
            .multiplyScalar(Math.cos(t))
            .addScaledVector(v, Math.sin(t))
            .multiplyScalar(114 * scale)
        const end = (i === 3 ? 1.13 : -0.55) * Math.PI + sign * 1.41 * Math.PI
        endpoint = point(end)
        tangent = endpoint.clone().sub(point(end - sign * 0.08))
        ctx.beginPath()
        for (let step = 64; step >= 0; step--) {
          const p = point(end - (sign * step * 1.41 * Math.PI) / 64)
          ctx.lineTo(p.x, p.y)
        }
      }
      const angle = tangent.angle()
      const length = Math.max(9, 16 * scale)
      for (const side of [-0.51, 0.51]) {
        ctx.moveTo(endpoint.x, endpoint.y)
        ctx.lineTo(
          endpoint.x - length * Math.cos(angle + side),
          endpoint.y - length * Math.sin(angle + side),
        )
      }
      this.stroke(Math.max(2, 3.4 * scale))
      ctx.beginPath()
      ctx.arc(0, 0, Math.max(4, 7 * scale), 0, Math.PI * 2)
      ctx.fillStyle = blue
      ctx.fill()
      ctx.lineWidth = 2
      ctx.strokeStyle = '#fff'
      ctx.stroke()
      const tag = endpoint
        .clone()
        .normalize()
        .multiplyScalar(i < 3 ? 25 : 38)
        .add(endpoint)
      text((sign > 0 ? '+' : '−') + axisLabel(axis), tag.x, tag.y || -24)
    } else {
      const grip = space === 'gripper'
      const radius = (grip ? 78 : 45) * scale
      ctx.beginPath()
      ctx.arc(0, 0, radius, 0, Math.PI * 2)
      if (grip) ctx.setLineDash([5, 5])
      ctx.fillStyle = grip ? '#1455cc08' : '#1455cc32'
      ctx.fill()
      this.stroke(2)
      ctx.setLineDash([])
      if (!grip) {
        ctx.beginPath()
        ctx.arc(0, 0, scale < 0.65 ? 2.5 : 3.5, 0, Math.PI * 2)
        ctx.fillStyle = 'white'
        ctx.fill()
        if (scale > 0.65) {
          ctx.beginPath()
          ctx.moveTo(-9, 0)
          ctx.lineTo(9, 0)
          ctx.moveTo(0, -9)
          ctx.lineTo(0, 9)
          ctx.strokeStyle = 'white'
          ctx.lineWidth = 1.4
          ctx.stroke()
        }
      }
      const dx = x < 135 || (x > this.width * 0.6 && this.width - x > radius + 108) ? 1 : -1
      const aboveHeader = this.width >= 600 && y - radius < 105 && (x < 470 || x > this.width - 130)
      const dy = y < radius + 24 || aboveHeader ? 1 : -1
      ctx.beginPath()
      ctx.moveTo(dx * radius * 0.71, dy * radius * 0.71)
      ctx.lineTo(dx * (radius + 19), dy * (radius + 19))
      ctx.lineTo(dx * (radius + 55), dy * (radius + 19))
      this.stroke(1.4)
      text(grip ? '夹爪' : axis, dx * (radius + 70), dy * (radius + 19))
    }
    ctx.restore()
  }

  private stroke(width: number) {
    this.ctx.strokeStyle = 'white'
    this.ctx.lineWidth = width + 2
    this.ctx.stroke()
    this.ctx.strokeStyle = blue
    this.ctx.lineWidth = width
    this.ctx.stroke()
  }
}
