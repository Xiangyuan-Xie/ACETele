import { useState } from 'react'
import { SegmentedControl } from '@mantine/core'
import { IconArrowRight, IconArrowsMove, IconRotate3d } from '@tabler/icons-react'
import { JogButton, type JogControls } from './Jog'
import { axisLabel, coordinates, format, tcp } from './measurements'
import type { Feedback } from './protocol'

// One rounded quarter of a ring, rotated into each of the four positions.
// The SVG path itself is the hit target. The centre and the gaps are inert.
const sector =
  'M111.48,-94.28 A146 146 0 0 1 111.48,94.28 A8 8 0 0 1 99.72,94.77 L52.73,47.78 A8 8 0 0 1 51.90,37.45 A64 64 0 0 0 51.90,-37.45 A8 8 0 0 1 52.73,-47.78 L99.72,-94.77 A8 8 0 0 1 111.48,-94.28 Z'

const modes = [
  {
    value: 'move',
    label: (
      <>
        <IconArrowsMove size={18} />
        平移
      </>
    ),
  },
  {
    value: 'rotate',
    label: (
      <>
        <IconRotate3d size={19} />
        旋转
      </>
    ),
  },
]
const names = ['X 坐标', 'Y 坐标', 'Z 坐标', '滚转角', '俯仰角', '偏航角']

function directions(axes: string[], rotate: boolean) {
  // Preserve the familiar X/Z and Roll/Pitch layout, independent of plugin order.
  const [horizontal, vertical, extra] = rotate ? ['roll', 'pitch', 'yaw'] : ['x', 'z', 'y']
  const h = axes.includes(horizontal) ? horizontal : axes.includes(extra) ? extra : undefined
  const v = axes.includes(vertical)
    ? vertical
    : axes.includes(extra) && h !== extra
      ? extra
      : undefined
  return { h, v, third: axes.find((axis) => axis !== h && axis !== v) }
}

function directionName(axis: string, sign: number) {
  const index = coordinates.indexOf(axis)
  const way = sign > 0 ? '正' : '负'
  if (index < 3) return '沿基座 ' + axisLabel(axis) + ' 轴' + way + '方向移动'
  return '绕基座 ' + ['X', 'Y', 'Z'][index - 3] + ' 轴' + way + '向旋转'
}

export function Wheel({ feedback, controls }: { feedback: Feedback; controls: JogControls }) {
  const { info, state } = feedback
  const { translation_axes: move, rotation_axes: turn } = info
  const [mode, setMode] = useState(move.length ? 'move' : 'rotate')
  const rotate = mode === 'rotate'
  const axes = rotate ? turn : move
  const { h, v, third } = directions(axes, rotate)
  const held = controls.pressed?.space === 'ee_pose' ? controls.pressed.axis : undefined
  const index = held ? coordinates.indexOf(held) : -1
  const values = tcp(state.pose)
  const up = v === 'pitch' ? -1 : 1
  const buttons = [
    { axis: h, sign: 1 },
    { axis: v, sign: -up },
    { axis: h, sign: -1 },
    { axis: v, sign: up },
  ]

  function direction(axis: string, sign: number, quarter?: number) {
    const text = (sign < 0 ? '−' : '+') + axisLabel(axis)
    return (
      <JogButton
        key={text}
        controls={controls}
        channel={{ space: 'ee_pose', axis }}
        sign={sign}
        label={directionName(axis, sign)}
        disabled={!state.pose}
        className={quarter === undefined ? '' : 'sector quadrant-' + quarter}
      >
        {quarter === undefined ? (
          text
        ) : (
          <>
            <svg className="slice" viewBox="46 -100 100 200" aria-hidden="true">
              <path d={sector} />
            </svg>
            <span className="direction">
              {!rotate && <IconArrowRight size={22} stroke={1.8} />}
              <span>{text}</span>
            </span>
          </>
        )}
      </JogButton>
    )
  }

  return (
    <div className="wheel-section">
      {move.length > 0 && turn.length > 0 ? (
        <SegmentedControl
          id="wheel-mode"
          aria-label="末端运动方式"
          data={modes}
          fullWidth
          value={mode}
          onChange={(choice) => {
            controls.connection.end()
            setMode(choice)
          }}
        />
      ) : (
        <strong>{axes.length ? (rotate ? '旋转' : '平移') : '无可用的末端点动轴'}</strong>
      )}
      {!!axes.length && (
        <div className="wheel" role="group" aria-label={rotate ? '旋转轮盘' : '平移轮盘'}>
          {buttons.map(({ axis, sign }, i) => axis && direction(axis, sign, i))}
          <div className="hub" aria-live="off">
            {index >= 0 ? (
              <>
                <span>{names[index]}</span>
                <b>
                  {format(values[index])}
                  {index < 3 ? <small> mm</small> : '°'}
                </b>
              </>
            ) : (
              [h, v]
                .filter((a): a is string => !!a)
                .map(axisLabel)
                .join(' / ')
            )}
          </div>
        </div>
      )}
      {third && (
        <div className="third-axis" role="group" aria-label={axisLabel(third)}>
          {direction(third, -1)}
          {direction(third, 1)}
        </div>
      )}
      <p className="wheel-hint">
        {!state.pose ? (
          '尚未收到末端位姿数据。'
        ) : !axes.length ? (
          ''
        ) : held ? (
          <>
            <span className="pointer-hint">松开鼠标按键或将指针移出按键区域，即可结束点动。</span>
            <span className="touch-hint">手指抬起或滑出按键区域时，点动结束。</span>
            <span className="keyboard-hint">松开按键、按 Esc 或移开焦点即可结束点动。</span>
          </>
        ) : (
          '按住轮盘上的方向键点动，切换方向前请先松开。'
        )}
      </p>
    </div>
  )
}
