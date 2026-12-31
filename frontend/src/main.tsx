import { useEffect, useMemo, useState, useSyncExternalStore } from 'react'
import { createRoot } from 'react-dom/client'
import { ActionIcon, Button, MantineProvider, SegmentedControl, createTheme } from '@mantine/core'
import { useMediaQuery } from '@mantine/hooks'
import { Group, Panel, Separator, useDefaultLayout } from 'react-resizable-panels'
import '@mantine/core/styles/baseline.css'
import '@mantine/core/styles/default-css-variables.css'
import '@mantine/core/styles/global.css'
import '@mantine/core/styles/UnstyledButton.css'
import '@mantine/core/styles/Button.css'
import '@mantine/core/styles/ActionIcon.css'
import '@mantine/core/styles/Loader.css'
import '@mantine/core/styles/Input.css'
import '@mantine/core/styles/FloatingIndicator.css'
import '@mantine/core/styles/SegmentedControl.css'
import '@mantine/core/styles/Popover.css'
import 'uplot/dist/uPlot.min.css'
import './style.css'
import './controls.css'
import './readings.css'
import { Connection } from './connection'
import { Inspector } from './Inspector'
import { Viewport } from './Viewport'
import { JointPlot, MonitorReadings, useHistory } from './JointPlot'
import { JointStrip, PoseReadings } from './Readings'
import { status, Toolbar } from './Status'
import { readings, supportsWheel } from './measurements'
import type { Channel } from './protocol'

const theme = createTheme({
  primaryColor: 'blue',
  defaultRadius: 'md',
  fontFamily: 'Inter, system-ui, "PingFang SC", "Microsoft YaHei", "Noto Sans CJK SC", sans-serif',
  respectReducedMotion: true,
  components: {
    ActionIcon: ActionIcon.extend({ defaultProps: { variant: 'subtle', color: 'dark', size: 36 } }),
    Button: Button.extend({ defaultProps: { fw: 550 } }),
    SegmentedControl: SegmentedControl.extend({
      defaultProps: { withItemsBorders: false, transitionDuration: 90 },
    }),
  },
})

function Workspace() {
  const screen = useSyncExternalStore(connection.subscribe, connection.getScreen)
  const { snapshot: s, pressed } = screen
  const f = s?.feedback
  const owned = !!(s?.manual && s.owner && s.live && f)
  const [plotOpen, setPlotOpen] = useState(false)
  const [ee, setEE] = useState(false)
  const [selected, select] = useState<Channel>()
  const rows = useMemo(() => (f ? readings(f) : []), [f])
  const data = useHistory(s, rows)
  const cartesian =
    !!f && (!f.info.control_modes.includes('joint') || (ee && supportsWheel(f.info)))
  const plot = !!f && plotOpen
  const togglePlot = () => setPlotOpen(!plotOpen)
  const state = status(screen)
  const narrow = useMediaQuery('(max-width: 800px)', false, { getInitialValueInEffect: false })
  const dock = useDefaultLayout({
    id: 'acetele-controls',
    panelIds: owned ? ['instruments', 'inspector-pane'] : ['instruments'],
    onlySaveAfterUserInteractions: true,
  })
  const charts = useDefaultLayout({
    id: 'acetele-charts',
    panelIds: plot ? ['model-pane', 'plot-pane'] : ['model-pane'],
    onlySaveAfterUserInteractions: true,
  })

  useEffect(() => {
    if (!owned) {
      select(undefined)
      setEE(false)
    }
  }, [owned])

  return (
    <>
      <Toolbar screen={screen} connection={connection} state={state} />
      <main
        data-control={owned ? (cartesian ? 'wheel' : 'joint') : 'monitor'}
        data-chart={plot || undefined}
      >
        <Group
          id="workspace"
          orientation="horizontal"
          disabled={narrow}
          defaultLayout={dock.defaultLayout}
          onLayoutChanged={dock.onLayoutChanged}
        >
          <Panel id="instruments" minSize={360}>
            <Group
              id="views"
              orientation="vertical"
              disabled={narrow}
              defaultLayout={charts.defaultLayout}
              onLayoutChanged={charts.onLayoutChanged}
            >
              <Panel id="model-pane" minSize="40%">
                <Viewport
                  screen={screen}
                  selected={owned ? selected : undefined}
                  notice={state.notice}
                  plot={plot}
                  togglePlot={togglePlot}
                />
              </Panel>
              {plot && (
                <>
                  <Separator className="divider" aria-label="调整曲线高度" />
                  <Panel id="plot-pane" defaultSize={264} minSize={176} maxSize="60%">
                    <JointPlot
                      data={data}
                      names={f.info.joint_names}
                      live={!!s?.live}
                      toggle={togglePlot}
                    />
                  </Panel>
                </>
              )}
            </Group>
            {f &&
              owned &&
              (cartesian ? (
                <JointStrip rows={rows} />
              ) : (
                <PoseReadings feedback={f} layout="strip" />
              ))}
            {f && !owned && !plot && (
              <MonitorReadings rows={rows} data={data} live={!!s?.live} toggle={togglePlot} />
            )}
          </Panel>
          {owned && f && (
            <>
              <Separator className="divider" aria-label="调整控制面板宽度" />
              <Panel
                id="inspector-pane"
                groupResizeBehavior="preserve-pixel-size"
                defaultSize={416}
                minSize={336}
                maxSize={520}
              >
                <Inspector
                  feedback={f}
                  rows={rows}
                  connection={connection}
                  pressed={pressed}
                  cartesian={cartesian}
                  selected={selected}
                  onChange={(next, row) => {
                    setEE(next)
                    select(row)
                  }}
                />
              </Panel>
            </>
          )}
        </Group>
      </main>
    </>
  )
}
const connection = new Connection()
createRoot(document.getElementById('root')!).render(
  <MantineProvider theme={theme} forceColorScheme="light">
    <Workspace />
  </MantineProvider>,
)
