import { Button } from '@mantine/core'
import {
  IconAlertTriangle,
  IconDeviceGamepad2,
  IconDeviceVisionPro,
  IconHexagon3d,
  IconPlayerStopFilled,
  IconPlugConnectedX,
} from '@tabler/icons-react'
import type { Screen, Connection } from './connection'

const sources: Record<string, string> = {
  web: '网页点动',
  ace_leader: 'ACE Leader',
  xr: 'XRoboToolkit',
  joystick: '手柄',
  keyboard: '键盘',
}
export const sourceName = (source: string) => sources[source] ?? source
const phases = {
  idle: '待机',
  syncing: '同步中',
  hold: '保持中',
  tracking: '跟随中',
  stopped: '已收到停止确认',
}
const causes: Record<string, string> = {
  'Waiting for operator': '',
  'Waiting for synchronization': '',
  Released: '',
  'Synchronization requested': '正在重新同步…',
  'Operator restarted': '输入端已重启，等待重新同步。',
  'Operator input expired': '操作指令超时，机械臂已进入保持状态。',
  'Decelerating after input loss': '输入中断，机械臂正在减速。',
  'Jog expired': '点动指令超时，本次点动已结束。',
  'Local motion loop stalled': '控制程序响应超时，已转入保持状态。',
  'Leader session ended': '本次遥操作已结束。',
}

export function holdReason({ snapshot }: Screen) {
  const f = snapshot?.feedback
  if (!snapshot?.live || f?.phase !== 'hold' || !f.reason) return ''
  return causes[f.reason] ?? f.reason
}

const verify = '请在现场确认机械臂是否停稳。'
const emergency = '如遇危险，请使用现场的独立硬件急停装置。'
const reconnect = '正在重新连接…'

interface Status {
  title: string
  phase?: string
  notice?: [string, string, string]
}

export function status({ snapshot: s, offline, pressed }: Screen): Status {
  const f = s?.feedback
  if (f?.state.fault)
    return { title: '设备故障', notice: ['设备故障', f.state.fault, '请在现场检查机械臂。'] }
  if (f?.phase === 'stopped') {
    if (f.reason === 'Stale state')
      return {
        title: '测量数据超时',
        notice: ['测量数据超时，本次控制已结束。', verify, '无法通过网页恢复控制。'],
      }
    return { title: '已收到停止确认', notice: ['本次控制已结束', verify, '无法通过网页恢复控制。'] }
  }
  if (s?.stopped)
    return offline
      ? { title: '连接已断开', notice: ['未收到停止确认', '连接已断开。' + verify, emergency] }
      : { title: '已请求停止', notice: ['正在等待设备确认', verify, emergency] }
  if (offline) {
    if (!f) return { title: '无法连接工作台，正在重试…' }
    return {
      title: '连接已断开',
      notice: s?.manual
        ? [
            reconnect,
            '当前显示断线前的数据。网页无法发送点动或停止指令。',
            '连接恢复后，请重新获取控制权。',
          ]
        : [reconnect, '当前显示断线前的数据，无法据此判断机械臂的实际位置。', ''],
    }
  }
  if (!f) return { title: s ? '等待设备数据…' : '正在连接工作台…' }
  if (!s.live)
    return {
      title: '设备数据未更新',
      notice: [
        s.manual ? '暂时无法点动' : '设备数据未更新',
        '当前显示上次接收的数据，可能与设备实际状态不符。',
        s.manual ? '读数恢复后，请重新获取控制权。' : '',
      ],
    }
  const busy = s.occupied && !s.owner
  const phase = busy
    ? '其他窗口已获取控制权'
    : s.manual && (pressed || f.phase === 'tracking')
      ? '点动中'
      : phases[f.phase]
  return { title: '已连接', phase }
}

export function Notice({
  notice,
  offline,
}: {
  notice: NonNullable<Status['notice']>
  offline: boolean
}) {
  const Icon = offline ? IconPlugConnectedX : IconAlertTriangle
  return (
    <div id="notice" role="alert">
      <Icon size={24} />
      <div>
        <strong>{notice[0]}</strong>
        <p>{notice[1]}</p>
        {notice[2] && <p>{notice[2]}</p>}
      </div>
    </div>
  )
}

function claimHint(screen: Screen) {
  if (screen.snapshot?.occupied) return '请先在原窗口点击“释放控制权”。'
  if (screen.reclaim === 'changed') return '设备信息已变更。请核对设备后重新获取控制权。'
  if (screen.reclaim === 'released') return '继续点动前，请重新获取控制权。'
  return '请确认机械臂活动范围内无人员或障碍物。'
}

export function Toolbar({
  screen,
  connection,
  state,
}: {
  screen: Screen
  connection: Connection
  state: Status
}) {
  const { session, snapshot: s, offline, pressed } = screen
  const f = s?.feedback
  const manual = !!session?.manual
  const owner = !!(s?.live && s.owner)
  const busy = s?.occupied && !owner
  const SourceIcon = session?.source === 'xr' ? IconDeviceVisionPro : IconDeviceGamepad2
  return (
    <header className="toolbar" data-access={owner ? 'owner' : manual ? 'available' : 'monitor'}>
      <h1>
        <IconHexagon3d size={33} /> ACETele
      </h1>
      <div className="identity">
        {f && (
          <strong id="model" title={f.info.name}>
            {f.info.name}
          </strong>
        )}
        <div
          className="status"
          role="status"
          data-tone={state.notice || offline ? 'warning' : s?.live ? 'online' : 'waiting'}
        >
          <i className="dot" />
          <span id="connection">{state.title}</span>
          {state.phase && <span id="phase">{state.phase}</span>}
        </div>
      </div>
      {manual ? (
        <>
          {!owner && s?.live && <span className="claim-hint">{claimHint(screen)}</span>}
          {!busy && !state.notice && (
            <Button
              id="claim"
              variant={owner ? 'subtle' : 'filled'}
              disabled={!s?.live}
              onClick={() => connection.toggleClaim()}
            >
              {owner ? '释放控制权' : '获取控制权'}
            </Button>
          )}
          {owner && (
            <Button
              id="hold"
              title="结束当前点动，保留控制权。"
              aria-keyshortcuts="Escape"
              variant="default"
              disabled={!pressed && f?.phase === 'hold'}
              onClick={() => connection.hold()}
            >
              保持<kbd aria-hidden="true">Esc</kbd>
            </Button>
          )}
          <Button
            id="stop"
            title="向设备发送停止请求。停止后无法通过网页恢复控制。"
            color="red"
            disabled={offline || !s?.manual || s.stopped}
            onClick={() => connection.stop()}
            leftSection={<IconPlayerStopFilled size={14} />}
          >
            软件停止
          </Button>
        </>
      ) : (
        session && (
          <div className="source-info">
            <SourceIcon size={21} />
            <span id="source">{sourceName(session.source)}</span>
            <span id="readonly">只读</span>
          </div>
        )
      )}
    </header>
  )
}
