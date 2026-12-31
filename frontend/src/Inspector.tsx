import { useState } from 'react'
import { SegmentedControl } from '@mantine/core'
import type { Connection } from './connection'
import type { Axis, Channel, Feedback } from './protocol'
import { format, supportsWheel, type Reading } from './measurements'
import { JogPair, ToolRow } from './Jog'
import { FrameName, PoseReadings } from './Readings'
import { Wheel } from './Wheel'

const speeds = [
  { value: 0.25, label: '微调 0.25×' },
  { value: 1, label: '标准 1×' },
]

interface InspectorProps {
  feedback: Feedback
  rows: Reading[]
  connection: Connection
  pressed?: Axis
  cartesian: boolean
  selected?: Channel
  onChange: (cartesian: boolean, selected?: Channel) => void
}

function JointRow({
  row,
  checked,
  choose,
}: {
  row: Reading
  checked: boolean
  choose: () => void
}) {
  const { fraction, value } = row
  const position = Math.min(1, Math.max(0, fraction ?? 0)) * 100
  const origin = row.space === 'joint' ? 50 : 0
  const atLimit =
    row.space === 'joint' && fraction !== undefined && (fraction < 0.03 || fraction > 0.97)
  return (
    <label className="axis-row" title={row.details ?? row.label}>
      <input
        type="radio"
        name="actuator"
        aria-label={row.label}
        checked={checked}
        disabled={value === undefined}
        onChange={choose}
      />
      <span className="axis-name">{row.label}</span>
      <span
        className="travel"
        aria-hidden="true"
        data-centered={origin !== 0 || undefined}
        data-limit={atLimit || undefined}
      >
        {fraction !== undefined && (
          <>
            <span
              style={{
                left: Math.min(origin, position) + '%',
                width: Math.abs(position - origin) + '%',
              }}
            />
            <i style={{ left: position + '%' }} />
          </>
        )}
      </span>
      <b>
        {format(value)}
        {value !== undefined && row.unit}
      </b>
    </label>
  )
}

function hint(row?: Reading) {
  if (row?.space === 'gripper') return '按住“张开”或“闭合”，松开后保持当前开度。'
  if (row?.space === 'hand') return '按住加号或减号键调节，松开后保持当前位置。'
  return '按住加号或减号键点动，松开后保持当前位置。'
}

export function Inspector({
  feedback,
  rows,
  connection,
  pressed,
  cartesian,
  selected,
  onChange,
}: InspectorProps) {
  const [speed, setSpeed] = useState(1)
  const { info } = feedback
  const controls = { connection, speed, pressed }
  const current = rows.find((row) => row.space === selected?.space && row.axis === selected.axis)
  const tools = rows.filter((row) => row.space !== 'joint')
  const prompt = info.hand_names.length
    ? '请选择控制对象'
    : info.has_gripper
      ? '请选择关节或夹爪'
      : '请选择关节'
  function choose(ee: boolean, row?: Reading) {
    connection.end()
    onChange(ee, row && { space: row.space, axis: row.axis })
  }
  const rate = (
    <div className="speed-row">
      <span>点动速度</span>
      <SegmentedControl
        id="speed"
        aria-label="点动速度"
        data={speeds}
        value={speed}
        onChange={(v) => {
          connection.end()
          setSpeed(v)
        }}
      />
    </div>
  )
  return (
    <aside
      id="panel"
      className={cartesian ? 'cartesian-panel' : 'joint-panel'}
      aria-label="手动控制"
    >
      <div className="panel-tabs">
        {info.control_modes.length > 1 && supportsWheel(info) ? (
          <div className="modes" role="group" aria-label="点动方式">
            <button
              type="button"
              id="joint"
              aria-pressed={!cartesian}
              onClick={() => {
                if (cartesian) choose(false)
              }}
            >
              关节点动
            </button>
            <button
              type="button"
              id="ee_pose"
              aria-pressed={cartesian}
              onClick={() => {
                if (!cartesian) choose(true)
              }}
            >
              末端点动
            </button>
          </div>
        ) : (
          <h2>{cartesian ? '末端点动' : '关节点动'}</h2>
        )}
        {cartesian ? (
          <FrameName feedback={feedback} />
        ) : (
          <span className="mobile-value">实测值</span>
        )}
      </div>
      {cartesian ? (
        <>
          <Wheel feedback={feedback} controls={controls} />
          <PoseReadings
            layout="dial"
            active={pressed?.space === 'ee_pose' ? pressed.axis : undefined}
            feedback={feedback}
          />
          <div className="tool-controls">
            {rate}
            {tools.map((row) => (
              <ToolRow key={row.space + row.axis} row={row} controls={controls} />
            ))}
          </div>
        </>
      ) : (
        <>
          <div className="row-head">
            <span>关节</span>
            <span>行程</span>
            <span>实测值</span>
          </div>
          <div id="rows" role="radiogroup" aria-label="选择关节或末端执行器">
            {rows.map((row, i) => (
              <div
                key={row.space + row.axis}
                className={i > 0 && rows[i - 1].space !== row.space ? 'tool-divider' : undefined}
              >
                <JointRow row={row} checked={current === row} choose={() => choose(false, row)} />
              </div>
            ))}
          </div>
          <div className="joint-controls">
            {rate}
            {current ? (
              <JogPair controls={controls} row={current} />
            ) : (
              <div className="selection-prompt">{prompt}</div>
            )}
            <div className="jog-hint">
              {current && (
                <p>
                  {current.value === undefined
                    ? '尚未收到' + (current.space === 'hand' ? '灵巧手' : '夹爪') + '数据。'
                    : hint(current)}
                </p>
              )}
              <small>切换窗口时自动释放控制权。</small>
            </div>
          </div>
        </>
      )}
    </aside>
  )
}
