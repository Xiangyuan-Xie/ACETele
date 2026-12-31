import { useEffect, useRef, useState } from 'react'
import { ActionIcon, NativeSelect, Popover } from '@mantine/core'
import {
  IconChevronDown,
  IconChevronLeft,
  IconChevronRight,
  IconStack2,
  IconX,
} from '@tabler/icons-react'
import { version } from '../package.json'
import { Viewer } from './viewer'
import type { Channel, RobotInfo, Session } from './protocol'
import { supportsWheel } from './measurements'
import type { Screen } from './connection'
import { PoseReadings } from './Readings'
import { PlotToggle } from './JointPlot'
import { holdReason, Notice, sourceName, type status } from './Status'

const streams = [
  { value: 'front_color', label: '前置 · 彩色' },
  { value: 'front_depth', label: '前置 · 深度' },
  { value: 'wrist_color', label: '腕部 · 彩色' },
  { value: 'wrist_depth', label: '腕部 · 深度' },
]

function Camera({ close }: { close: () => void }) {
  const [stream, setStream] = useState(streams[0].value)
  const image = useRef<HTMLImageElement>(null)
  const [available, setAvailable] = useState(false)
  useEffect(() => {
    const controller = new AbortController()
    const { signal } = controller
    const element = image.current!
    let previous = ''
    let timer: number
    async function refresh() {
      try {
        if (document.hidden) return
        const response = await fetch('/camera/' + stream, {
          cache: 'no-store',
          signal: AbortSignal.any([signal, AbortSignal.timeout(1200)]),
        })
        if (response.status !== 200) throw Error()
        const frame = await response.blob()
        if (signal.aborted) return
        if (previous) URL.revokeObjectURL(previous)
        element.src = previous = URL.createObjectURL(frame)
        await element.decode()
        if (!signal.aborted) setAvailable(true)
      } catch {
        if (!signal.aborted) setAvailable(false)
      } finally {
        if (!signal.aborted) timer = window.setTimeout(refresh, 120)
      }
    }
    setAvailable(false)
    refresh()
    return () => {
      controller.abort()
      clearTimeout(timer)
      if (previous) URL.revokeObjectURL(previous)
    }
  }, [stream])
  return (
    <aside id="preview">
      <div className="panel-bar">
        <NativeSelect
          size="xs"
          id="stream"
          aria-label="选择相机画面"
          data={streams}
          value={stream}
          onChange={(event) => setStream(event.currentTarget.value)}
        />
        <ActionIcon id="hide-camera" aria-label="关闭预览" onClick={close}>
          <IconX size={15} />
        </ActionIcon>
      </div>
      {!available && (
        <div id="camera-state" role="status">
          正在等待相机画面…
        </div>
      )}
      <img ref={image} alt="实时相机预览" hidden={!available} />
    </aside>
  )
}

interface HelpProps {
  session?: Session
  info?: RobotInfo
  ready: boolean
}

function Help({ session, info, ready, back }: HelpProps & { back: () => void }) {
  return (
    <div className="help">
      <button type="button" autoFocus onClick={back}>
        <IconChevronLeft size={16} />
        返回视图菜单
      </button>
      {ready && (
        <>
          <h3>三维视图</h3>
          <p className="mouse-help">
            按住鼠标左键拖动可旋转视角，按住右键拖动可平移视图。使用滚轮缩放模型。
          </p>
          <p className="touch-help">
            单指拖动旋转视角，双指拖动平移视图。双指捏合或张开可缩放模型。
          </p>
          <p className="mouse-help">
            三维视图获得焦点后，按方向键平移视图，按 Shift + 方向键旋转视角。
          </p>
          <p>模型移出画面时，选择“视图”中的“重置视角”。</p>
        </>
      )}
      {session?.manual ? (
        <>
          <h3>手动控制</h3>
          <p>请先核对设备名称和实测读数，再获取控制权。</p>
          {info?.control_modes.includes('joint') && (
            <p>选择关节后，按住加号或减号键调节角度。选择关节不会触发运动。</p>
          )}
          {info && supportsWheel(info) && (
            <p>
              末端点动以机器人基座坐标系为准，不随观察视角变化。轮盘中央显示实测值。切换方向前请先松开按键，滑至相邻按键不会自动换向。
            </p>
          )}
          {info?.has_gripper && (
            <p>按住“张开”或“闭合”调节夹爪。闭合度为 0% 时完全张开，100% 时完全闭合。</p>
          )}
          {!!info?.hand_names.length && (
            <p>灵巧手各轴沿用设备提供的名称。未收到对应读数时，无法点动该轴。</p>
          )}
          <p>选择“微调”可将点动速度降至标准速度的四分之一。切换速度后需重新按下点动键。</p>
          <p>
            按 Tab 将焦点移至点动键，按住空格键或 Enter 点动。松开按键、点击“保持”或按 Esc
            均可结束当前点动。
          </p>
          <p>点击“释放控制权”后，其他窗口可获取控制权。切换窗口时自动释放控制权。</p>
          <h3>软件停止</h3>
          <p>
            停止后无法通过网页恢复控制。请在现场确认机械臂是否停稳。如遇危险，请使用现场的独立硬件急停装置。
          </p>
        </>
      ) : (
        session && (
          <>
            <h3>只读模式</h3>
            <p>机械臂由 {sourceName(session.source)} 控制。只读模式下可查看设备读数和曲线。</p>
          </>
        )
      )}
      <h3>关节曲线</h3>
      <p>
        点击图例中的关节名称可隐藏对应曲线，再次点击可恢复显示。也可选中名称后按 Enter
        或空格键切换。数据中断的时段在曲线中留空。刷新页面将清空历史曲线。
      </p>
      {session?.camera && (
        <>
          <h3>相机预览</h3>
          <p>从“视图”菜单选择“相机预览”即可查看画面。关闭预览不影响相机采集。</p>
        </>
      )}
    </div>
  )
}

interface MenuProps extends HelpProps {
  viewer?: Viewer
  target: boolean
  camera: boolean
  onCamera: (value: boolean) => void
  overlay: boolean
  onOverlay: (value: boolean) => void
}

function ViewMenu({
  viewer,
  session,
  info,
  ready,
  target,
  camera,
  onCamera,
  overlay,
  onOverlay,
}: MenuProps) {
  const [open, setOpen] = useState(false)
  const [help, setHelp] = useState(false)
  const [grid, setGrid] = useState(true)
  const [axes, setAxes] = useState(false)
  function toggle(id: string, label: string, checked: boolean, update: (value: boolean) => void) {
    return (
      <label>
        {label}
        <input
          type="checkbox"
          id={id}
          checked={checked}
          onChange={(e) => update(e.target.checked)}
        />
      </label>
    )
  }
  return (
    <Popover
      opened={open}
      onChange={setOpen}
      trapFocus
      returnFocus
      position="bottom-start"
      offset={8}
      width={help ? 360 : 250}
      radius="md"
      transitionProps={{ duration: 80 }}
      shadow="md"
    >
      <Popover.Target>
        <button
          type="button"
          className="view-trigger"
          onClick={() => {
            setHelp(false)
            setOpen(!open)
          }}
        >
          <IconStack2 size={18} />
          视图
          <IconChevronDown size={15} />
        </button>
      </Popover.Target>
      <Popover.Dropdown className="view-menu" aria-label={help ? '操作说明' : '视图菜单'}>
        {help ? (
          <Help session={session} info={info} ready={ready} back={() => setHelp(false)} />
        ) : (
          <>
            {viewer && ready && (
              <>
                <button
                  type="button"
                  id="reset"
                  onClick={() => {
                    viewer.fit()
                    setOpen(false)
                  }}
                >
                  重置视角
                </button>
                <hr />
                {toggle('grid', '地面网格', grid, (v) => {
                  setGrid(v)
                  viewer.showGrid(v)
                })}
                {toggle('axes', '基座与末端坐标系', axes, (v) => {
                  setAxes(v)
                  viewer.showAxes(v)
                })}
                {target && toggle('overlay', '叠加目标姿态', overlay, onOverlay)}
                <hr />
              </>
            )}
            {session?.camera &&
              toggle('camera', '相机预览', camera, (v) => {
                onCamera(v)
                setOpen(false)
              })}
            <button type="button" onClick={() => setHelp(true)}>
              操作说明
              <IconChevronRight size={18} />
            </button>
            <hr />
            <div className="build-info">
              {session && (
                <div>
                  <span id="transport">{session.transport === 'zmq' ? 'ZeroMQ' : 'ROS 2'}</span> ·{' '}
                  <span id="rate" title="控制频率">
                    {session.hz} Hz
                  </span>
                </div>
              )}
              ACETele v{version}
            </div>
          </>
        )}
      </Popover.Dropdown>
    </Popover>
  )
}

interface ViewportProps {
  screen: Screen
  selected?: Channel
  notice?: ReturnType<typeof status>['notice']
  plot: boolean
  togglePlot: () => void
}

export function Viewport({ screen, selected, notice, plot, togglePlot }: ViewportProps) {
  const root = useRef<HTMLDivElement>(null)
  const label = useRef<HTMLDivElement>(null)
  const [viewer, setViewer] = useState<Viewer>()
  const [ready, setReady] = useState(false)
  const [overlay, setOverlay] = useState(false)
  const [camera, setCamera] = useState(false)
  const { snapshot: s, session, offline, pressed } = screen
  const f = s?.feedback
  const target = f?.target
  const canOverlay = !!(target && (target.positions || target.hand || target.gripper !== null))
  const monitor = !s?.owner
  const measured = !f ? '模型预览' : s.live ? '实测姿态' : offline ? '断线前的姿态' : '上次实测姿态'
  const reason = holdReason(screen)
  useEffect(() => {
    try {
      const instance = new Viewer(root.current!, label.current!, setReady)
      setViewer(instance)
      return () => instance.dispose()
    } catch {
      label.current!.textContent = '浏览器不支持 WebGL 2。仍可查看设备读数。'
    }
  }, [])
  useEffect(() => {
    if (f) viewer?.update(f)
    else if (s) viewer?.resetPreview()
  }, [s, viewer])
  useEffect(() => viewer?.mark(pressed ?? selected), [viewer, pressed, selected])
  return (
    <section id="scene" aria-label="三维视图" data-paused={!!notice || undefined}>
      <div className="scene-bar">
        <ViewMenu
          viewer={viewer}
          session={session}
          info={f?.info}
          ready={ready}
          target={canOverlay}
          camera={camera}
          onCamera={setCamera}
          overlay={overlay}
          onOverlay={(v) => {
            setOverlay(v)
            viewer?.showTarget(v)
          }}
        />
        <span id="measured">{measured}</span>
        {overlay && canOverlay && ready && <span className="target-key">目标姿态</span>}
        {s?.live && s.age_ms != null && <span id="age">{s.age_ms} ms 前更新</span>}
      </div>
      <div className="model-area">
        <div
          id="viewer"
          ref={root}
          role="group"
          tabIndex={viewer ? 0 : undefined}
          aria-label="三维机器人模型"
        />
        <div id="load" className="empty" role="status" ref={label}>
          正在连接工作台…
        </div>
      </div>
      {monitor && f && <PoseReadings layout="monitor" feedback={f} />}
      {camera && session?.camera && <Camera close={() => setCamera(false)} />}
      {!plot && s?.owner && <PlotToggle open={false} toggle={togglePlot} />}
      {reason && (
        <div role="status" className="hold-reason">
          {reason}
        </div>
      )}
      {notice && <Notice notice={notice} offline={offline} />}
    </section>
  )
}
