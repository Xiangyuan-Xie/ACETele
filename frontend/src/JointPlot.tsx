import { memo, useEffect, useMemo, useRef, useState } from 'react'
import { NativeSelect } from '@mantine/core'
import { IconChartLine, IconChevronDown, IconChevronUp } from '@tabler/icons-react'
import uPlot from 'uplot'
import { format, jointColor, type Reading } from './measurements'
import type { Snapshot } from './protocol'

type Column = (number | null)[]
interface Sample {
  time: number
  values: Column
}
interface Traces {
  key: string
  times: number[]
  columns: Column[]
}
const empty: Traces = { key: '', times: [], columns: [] }

// Retain samples even while the plot is collapsed or the operator changes panels.
// The device timestamp identifies duplicate samples. Spacing uses the leader clock.
export function useHistory(snapshot: Snapshot | undefined, rows: Reading[]) {
  const info = snapshot?.feedback?.info
  const key = info
    ? JSON.stringify([
        info.name,
        info.model_id,
        info.joint_names,
        info.has_gripper,
        info.hand_names,
      ])
    : ''
  const buffer = useMemo(
    () => ({ samples: [] as Sample[], previous: -1, gap: false, timer: 0 }),
    [key],
  )
  const [data, setData] = useState(empty)
  useEffect(() => () => clearTimeout(buffer.timer), [buffer])
  useEffect(() => {
    if (!snapshot?.live || !snapshot.feedback) {
      buffer.gap = true
      return
    }
    const stamp = snapshot.feedback.state.sampled_ns
    if (stamp === buffer.previous) return
    buffer.previous = stamp
    const samples = buffer.samples
    const time = (snapshot.pulse - (snapshot.age_ms ?? 0)) / 1000
    const last = samples.at(-1)?.time
    if (last !== undefined) {
      if (time <= last) samples.length = 0
      else if (buffer.gap || time - last > 0.5)
        samples.push({ time: (time + last) / 2, values: rows.map(() => null) })
    }
    buffer.gap = false
    samples.push({ time, values: rows.map((row) => row.value ?? null) })
    while (samples[0].time < time - 30) samples.shift()
    if (!buffer.timer)
      buffer.timer = window.setTimeout(() => {
        buffer.timer = 0
        const now = samples.at(-1)!.time
        setData({
          key,
          times: samples.map((s) => s.time - now),
          columns: rows.map((_, i) => samples.map((s) => s.values[i])),
        })
      }, 80)
  }, [buffer, key, snapshot, rows])
  return data.key === key ? data : empty
}

const Sparkline = memo(function Sparkline({ data, index }: { data: Traces; index: number }) {
  const values = data.columns[index]
  if (!values) return null
  const start = data.times.findIndex((t) => t >= -10)
  const points = values.slice(start).filter((n): n is number => n !== null)
  if (!points.length) return null
  const lo = Math.min(...points),
    hi = Math.max(...points)
  const mid = (hi + lo) / 2,
    range = Math.max(1, hi - lo)
  let path = '',
    y = 0,
    line = false
  for (let i = start; i < values.length; i++) {
    const n = values[i]
    if (n === null) {
      line = false
      continue
    }
    y = 20 - ((n - mid) * 31) / range
    path += (line ? 'L' : 'M') + (190 + data.times[i] * 19).toFixed(1) + ' ' + y.toFixed(1)
    line = true
  }
  return (
    <svg viewBox="0 0 192 40" preserveAspectRatio="none" aria-hidden="true">
      <path
        d={path}
        fill="none"
        stroke="currentColor"
        strokeWidth="1.6"
        vectorEffect="non-scaling-stroke"
      />
      {line && <circle cx="190" cy={y} r="2" fill="currentColor" />}
    </svg>
  )
})

export function PlotToggle({ open, toggle }: { open: boolean; toggle: () => void }) {
  const Chevron = open ? IconChevronDown : IconChevronUp
  return (
    <button
      type="button"
      className={'plot-toggle' + (open ? ' close' : '')}
      aria-expanded={open}
      aria-label={open ? '收起关节曲线' : '展开关节曲线'}
      onClick={toggle}
    >
      {!open && <IconChartLine size={18} />}
      {open ? (
        '收起'
      ) : (
        <span>
          <span className="plot-prefix">关节</span>曲线
        </span>
      )}
      <Chevron size={16} />
    </button>
  )
}

export function MonitorReadings({
  rows,
  data,
  live,
  toggle,
}: {
  rows: Reading[]
  data: Traces
  live: boolean
  toggle: () => void
}) {
  return (
    <section className="monitor-strip" aria-label="关节读数">
      <div className="strip-head">
        <h2>关节读数</h2>
        <span>{live ? '最近 10 秒' : '未更新'}</span>
        <PlotToggle open={false} toggle={toggle} />
      </div>
      <div className="trends">
        {rows.map((row, i) => (
          <div key={row.space + row.axis} title={row.details} data-space={row.space}>
            <div>
              <span>{row.label}</span>
              <b>
                {format(row.value)}
                {row.value != null && row.unit}
              </b>
            </div>
            <Sparkline data={data} index={i} />
          </div>
        ))}
      </div>
    </section>
  )
}

const windows = [5, 10, 30].map((sec) => ({ value: String(sec), label: '最近 ' + sec + ' 秒' }))
const axis = {
  stroke: '#55657a',
  font: '12px Inter, sans-serif',
  grid: { stroke: '#e7ebf0', width: 1 },
  ticks: { show: false },
  gap: 8,
}

function createChart(
  element: HTMLElement,
  legend: HTMLElement,
  names: string[],
  live: () => boolean,
) {
  function visibility(button: HTMLButtonElement, shown: boolean) {
    button.setAttribute('aria-pressed', String(shown))
    button.setAttribute('aria-label', (shown ? '隐藏 ' : '显示 ') + button.textContent + ' 的曲线')
  }
  const labels = names.map((name) => {
    const button = document.createElement('button')
    button.type = 'button'
    button.textContent = name
    visibility(button, true)
    return button
  })
  const size = () => ({ width: element.clientWidth, height: Math.max(60, element.clientHeight) })
  const graph = new uPlot(
    {
      ...size(),
      padding: [8, 28, 0, 0],
      legend: { live: false, mount: (_, table) => legend.replaceChildren(table) },
      hooks: {
        setSeries: [
          (plot, index) => {
            if (index) visibility(labels[index - 1], !!plot.series[index].show)
          },
        ],
      },
      cursor: { drag: { setScale: false, x: false, y: false }, focus: { prox: 12 } },
      scales: {
        x: { time: false, auto: false },
        y: {
          range: (_plot, lo, hi) => {
            if (!Number.isFinite(lo) || !Number.isFinite(hi)) return [-5, 5]
            const margin = Math.max(5, (hi - lo) * 0.1)
            return [lo - margin, hi + margin]
          },
        },
      },
      axes: [
        {
          ...axis,
          size: 30,
          space: 65,
          values: (_plot, ticks) =>
            ticks.map((n) => (n === 0 ? (live() ? '现在' : '上次更新') : n + ' s')),
        },
        { ...axis, size: 56, space: 32, values: (_plot, ticks) => ticks.map((n) => n + '°') },
      ],
      series: [
        {},
        ...labels.map((label, i) => ({
          label,
          stroke: jointColor(i),
          width: 1.8,
          pxAlign: false,
          points: { show: (plot: uPlot) => plot.data[0].length === 1, size: 5 },
        })),
      ],
    },
    [],
    element,
  )
  const resize = new ResizeObserver(() => graph.setSize(size()))
  resize.observe(element)
  return {
    graph,
    destroy() {
      resize.disconnect()
      graph.destroy()
      legend.replaceChildren()
    },
  }
}

export function JointPlot({
  data,
  names,
  live,
  toggle,
}: {
  data: Traces
  names: string[]
  live: boolean
  toggle: () => void
}) {
  const element = useRef<HTMLDivElement>(null)
  const legend = useRef<HTMLDivElement>(null)
  const chart = useRef<uPlot | null>(null)
  const [duration, setDuration] = useState('10')
  const key = JSON.stringify(names)
  const fresh = useRef(live)
  useEffect(() => {
    const instance = createChart(element.current!, legend.current!, names, () => fresh.current)
    chart.current = instance.graph
    return () => {
      instance.destroy()
      chart.current = null
    }
  }, [key])
  useEffect(() => {
    fresh.current = live
    chart.current?.redraw()
  }, [live])
  useEffect(() => {
    const graph = chart.current!
    if (!data.times.length) {
      graph.setData([[], ...names.map(() => [])])
      return
    }
    graph.batch(() => {
      graph.setData([data.times, ...data.columns.slice(0, names.length)], false)
      graph.setScale('x', { min: -Number(duration), max: 0 })
    })
  }, [key, data, duration])
  return (
    <section id="history" aria-label="关节曲线">
      <div className="plot-head">
        <h2>关节曲线</h2>
        {!live && <span>未更新</span>}
        <div className="legend" ref={legend} />
        <NativeSelect
          size="xs"
          variant="unstyled"
          data={windows}
          aria-label="选择曲线时间范围"
          value={duration}
          onChange={(e) => setDuration(e.target.value)}
        />
        <PlotToggle open toggle={toggle} />
      </div>
      <div className="plot" ref={element} />
      {!data.times.length && <p className="empty">尚未收到关节数据。</p>}
    </section>
  )
}
