import type { Feedback } from './protocol'
import { coordinates, format, labels, tcp, type Reading } from './measurements'

export function FrameName({ feedback }: { feedback: Feedback }) {
  const frame = feedback.state.pose?.frame
  return frame ? (
    <span className="frame" title={frame}>
      基座坐标系
    </span>
  ) : null
}

export function PoseReadings({
  feedback,
  layout,
  active,
}: {
  feedback: Feedback
  layout: 'monitor' | 'dial' | 'strip'
  active?: string
}) {
  const { info, state } = feedback
  const values = tcp(state.pose)
  const supported = [...info.translation_axes, ...info.rotation_axes]
  if (
    layout !== 'dial' &&
    !state.pose &&
    !info.tool_frame &&
    !info.control_modes.includes('ee_pose')
  )
    return null
  return (
    <section className={'readings pose ' + layout} aria-label="末端位姿">
      {layout !== 'dial' && (
        <div className="readings-heading">
          <h2>末端位姿</h2>
          <FrameName feedback={feedback} />
        </div>
      )}
      <div id="coordinates">
        {coordinates.map((axis, i) => {
          const readonly = layout === 'dial' && !supported.includes(axis)
          return (
            <div
              key={axis}
              className={axis === active ? 'current' : undefined}
              title={
                readonly
                  ? '仅供查看，不支持单独' +
                    (i < 3 ? '沿 ' + labels[i] + ' 轴平移。' : '绕 ' + labels[i - 3] + ' 轴旋转。')
                  : undefined
              }
            >
              <span>{labels[i]}</span>
              {readonly && <small className="readonly">只读</small>}
              <b>
                {format(values[i])}
                {values[i] != null && <small>{i < 3 ? ' mm' : '°'}</small>}
              </b>
            </div>
          )
        })}
      </div>
    </section>
  )
}

export function JointStrip({ rows }: { rows: Reading[] }) {
  return (
    <section className="readings joints strip" aria-label="关节角度">
      <div className="readings-heading">
        <h2>关节角度</h2>
      </div>
      <div className="joint-list">
        {rows
          .filter((row) => row.space === 'joint')
          .map((row) => (
            <div key={row.axis} title={row.details}>
              <span>{row.label}</span>
              <b>{format(row.value)}°</b>
            </div>
          ))}
      </div>
    </section>
  )
}
