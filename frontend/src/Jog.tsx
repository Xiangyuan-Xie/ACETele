import type { ReactNode } from 'react'
import { IconMinus, IconPlus } from '@tabler/icons-react'
import type { Connection } from './connection'
import type { Axis, Channel } from './protocol'
import { format, type Reading } from './measurements'

export interface JogControls {
  connection: Connection
  speed: number
  pressed?: Axis
}

interface JogButtonProps {
  controls: JogControls
  channel: Channel
  sign: number
  label: string
  disabled: boolean
  className?: string
  children: ReactNode
}

// All actuators, including wheel sectors, require a new physical press per stroke.
export function JogButton({
  controls,
  channel,
  sign,
  label,
  disabled,
  className = '',
  children,
}: JogButtonProps) {
  const { connection, speed, pressed } = controls
  const { space, axis } = channel
  const selected =
    pressed?.space === space && pressed.axis === axis && Math.sign(pressed.direction) === sign
  const begin = (button: HTMLButtonElement) =>
    connection.begin(button, { space, axis, direction: sign * speed })
  return (
    <button
      type="button"
      className={'jog ' + className}
      aria-label={label}
      disabled={disabled}
      data-pressed={selected || undefined}
      onPointerDown={(e) => {
        if (!e.isPrimary || e.button !== 0) return
        e.preventDefault()
        e.currentTarget.setPointerCapture(e.pointerId)
        begin(e.currentTarget)
      }}
      onPointerMove={(e) => {
        const button = e.currentTarget
        // Pointer capture preserves release outside the button. Hit-test the actual
        // shape as well, so a gap or a neighbouring sector ends the original jog.
        if (
          button.hasPointerCapture(e.pointerId) &&
          !button.contains(document.elementFromPoint(e.clientX, e.clientY))
        )
          connection.end(button)
      }}
      onLostPointerCapture={(e) => connection.end(e.currentTarget)}
      onContextMenu={(e) => e.preventDefault()}
      onKeyDown={(e) => {
        if (e.key !== ' ' && e.key !== 'Enter') return
        e.preventDefault()
        if (!e.repeat) begin(e.currentTarget)
      }}
      onKeyUp={(e) => {
        if (e.key === ' ' || e.key === 'Enter') connection.end(e.currentTarget)
      }}
      onBlur={(e) => connection.end(e.currentTarget)}
    >
      {children}
    </button>
  )
}

export function JogPair({
  controls,
  row,
  compact = false,
}: {
  controls: JogControls
  row: Reading
  compact?: boolean
}) {
  const gripper = row.space === 'gripper'
  return (
    <div className={compact ? 'jog-pair compact' : 'jog-pair'}>
      {[-1, 1].map((sign) => {
        const action = sign < 0 ? '张开' : '闭合'
        const label = gripper
          ? action + '夹爪'
          : (sign < 0 ? '减小 ' : '增大 ') + row.label + (row.space === 'joint' ? ' 的角度' : '')
        const Icon = sign < 0 ? IconMinus : IconPlus
        return (
          <JogButton
            key={sign}
            controls={controls}
            channel={row}
            sign={sign}
            label={label}
            disabled={row.value === undefined}
          >
            {gripper ? (
              action
            ) : (
              <>
                <Icon size={compact ? 18 : 22} />
                {!compact && <span>{row.label}</span>}
              </>
            )}
          </JogButton>
        )
      })}
    </div>
  )
}

export function ToolRow({ row, controls }: { row: Reading; controls: JogControls }) {
  return (
    <div id={row.space === 'gripper' ? 'gripper' : undefined} className="tool-row">
      <span title={row.details}>{row.label}</span>
      <b>
        {format(row.value)}
        {row.value !== undefined && row.unit}
      </b>
      <JogPair row={row} controls={controls} compact />
    </div>
  )
}
