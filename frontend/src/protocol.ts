export interface Pose {
  position: number[]
  quaternion: [number, number, number, number]
  frame: string
}

export interface RobotInfo {
  name: string
  model_id: string
  joint_names: string[]
  hand_names: string[]
  gripper_joints: { name: string; opened: number; closed: number }[]
  limits: [number, number][]
  control_modes: string[]
  translation_axes: string[]
  rotation_axes: string[]
  has_gripper: boolean
  tool_frame: string
}

export interface State {
  positions: number[] | null
  pose: Pose | null
  gripper: number | null
  hand: number[] | null
}

export interface Feedback {
  info: RobotInfo
  state: State & {
    positions: number[]
    sampled_ns: number
    fault: string
    velocities: number[] | null
    efforts: number[] | null
  }
  target: State | null
  phase: 'idle' | 'syncing' | 'tracking' | 'hold' | 'stopped'
  epoch: string
  reason: string
}

export interface Snapshot {
  feedback?: Feedback
  pulse: number
  live: boolean
  owner: boolean
  occupied: boolean
  manual: boolean
  stopped: boolean
  lease: string
  age_ms: number | null
}

export interface Session {
  manual: boolean
  camera: boolean
  source: string
  transport: string
  hz: number
}

export type Space = 'joint' | 'ee_pose' | 'gripper' | 'hand'
export type Channel = { space: Space; axis: string }
export type Axis = Channel & { direction: number }
