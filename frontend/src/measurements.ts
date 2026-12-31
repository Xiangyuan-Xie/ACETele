import { Euler, Quaternion } from 'three'
import type { Channel, Feedback, Pose, RobotInfo } from './protocol'

export function supportsWheel(info: RobotInfo) {
  return (
    info.control_modes.includes('ee_pose') &&
    (info.translation_axes.length > 0 || info.rotation_axes.length > 0)
  )
}

export const degrees = 180 / Math.PI
export const coordinates = ['x', 'y', 'z', 'roll', 'pitch', 'yaw']
export const labels = ['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw']
export const axisLabel = (axis: string) => labels[coordinates.indexOf(axis)]
export const format = (value?: number) => (value == null ? '—' : value.toFixed(1).replace('-', '−'))

export function tcp(pose?: Pose | null) {
  if (!pose) return []
  const r = new Euler().setFromQuaternion(new Quaternion(...pose.quaternion), 'ZYX')
  return [...pose.position.map((v) => v * 1000), r.x * degrees, r.y * degrees, r.z * degrees]
}

export function jointDetails({ info, state, target }: Feedback, i: number) {
  const [lo, hi] = info.limits[i]
  const tip = ['角度范围 ' + format(lo * degrees) + '° 至 ' + format(hi * degrees) + '°']
  if (state.velocities) tip.push('角速度 ' + state.velocities[i].toFixed(3) + ' rad/s')
  if (state.efforts) tip.push('力矩 ' + state.efforts[i].toFixed(3) + ' N·m')
  if (target?.positions) tip.push('目标角度 ' + format(target.positions[i] * degrees) + '°')
  return tip.join(' · ')
}

export interface Reading extends Channel {
  label: string
  value?: number
  fraction?: number
  unit: '°' | '%'
  details?: string
}

export function readings(feedback: Feedback) {
  const { info, state } = feedback
  const rows: Reading[] = info.joint_names.map((axis, i) => {
    const [lo, hi] = info.limits[i]
    return {
      space: 'joint',
      axis,
      label: axis,
      value: state.positions[i] * degrees,
      unit: '°',
      fraction: (state.positions[i] - lo) / (hi - lo),
      details: jointDetails(feedback, i),
    }
  })
  function append(space: 'hand' | 'gripper', axis: string, label: string, raw?: number | null) {
    const fraction = raw ?? undefined
    rows.push({
      space,
      axis,
      label,
      unit: '%',
      fraction,
      value: fraction === undefined ? undefined : fraction * 100,
      details:
        fraction === undefined
          ? space === 'gripper'
            ? '尚未收到夹爪数据。'
            : '尚未收到灵巧手数据。'
          : space === 'gripper'
            ? '0% 表示完全张开，100% 表示完全闭合。'
            : undefined,
    })
  }
  if (info.has_gripper) append('gripper', 'gripper', '夹爪闭合度', state.gripper)
  info.hand_names.forEach((axis, i) => append('hand', axis, axis, state.hand?.[i]))
  return rows
}

const palette = ['#1c69cf', '#9853bf', '#0a846b', '#bf6e1a', '#637298', '#bd4572', '#048099']
export const jointColor = (index: number) => palette[index % palette.length]
