import type { Axis, Session, Snapshot } from './protocol'

type EventMessage = Record<string, string | number>

export interface Screen {
  session?: Session
  snapshot?: Snapshot
  offline: boolean
  pressed?: Axis
  reclaim?: 'released' | 'changed'
}

// A single socket and control lease serve all panels in this browser tab.
export class Connection {
  private socket?: WebSocket
  private screen: Screen = { offline: false }
  private listeners = new Set<() => void>()
  private received = 0
  private releasedLease = ''
  private releasing = false
  private active?: { button: HTMLButtonElement; axis: Axis; lease: string }
  private stopped = false
  private timer?: number

  getScreen = () => this.screen

  subscribe = (notify: () => void) => {
    this.listeners.add(notify)
    return () => this.listeners.delete(notify)
  }

  private publish(next: Screen) {
    const previous = this.screen.snapshot
    let reclaim = this.screen.reclaim
    if (next.snapshot?.owner) reclaim = undefined
    else if (previous?.owner)
      reclaim =
        JSON.stringify(previous.feedback?.info) === JSON.stringify(next.snapshot?.feedback?.info)
          ? 'released'
          : 'changed'
    this.screen = { ...next, reclaim, pressed: this.active?.axis }
    this.listeners.forEach((notify) => notify())
  }

  private get sample() {
    return this.screen.offline ? undefined : this.screen.snapshot
  }

  constructor() {
    this.connect()
    window.addEventListener('blur', () => this.release())
    window.addEventListener('pagehide', () => this.release())
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) this.release()
    })
    window.addEventListener('keydown', (event) => {
      if (event.key === 'Escape' && !event.repeat) this.hold()
    })
    window.addEventListener('pointerup', () => this.end())
    window.addEventListener('pointercancel', () => this.end())
    window.setInterval(() => {
      if (this.received && performance.now() - this.received > 500) {
        this.release()
        this.received = 0
        this.socket?.close()
      }
    }, 100)
  }

  private async connect() {
    try {
      const response = await fetch('/api/session', {
        headers: { 'X-ACETele-UI': '1' },
        cache: 'no-store',
        signal: AbortSignal.timeout(3000),
      })
      if (!response.ok) throw Error('session')
      const { token, ...session }: Session & { token: string } = await response.json()
      const ws = new WebSocket('ws://' + location.host + '/live', ['acetele', token])
      this.socket = ws
      ws.onmessage = (event) => {
        const next: Snapshot = JSON.parse(event.data)
        if (this.stopped && !next.stopped) return
        this.received = performance.now()
        if (!next.owner) this.releasing = false
        if (next.lease !== this.releasedLease) this.releasedLease = ''
        if (
          this.active &&
          (!next.live || !next.owner || (this.active.lease && this.active.lease !== next.lease))
        )
          this.cancel()
        this.stopped ||= next.stopped
        this.publish({ session, snapshot: next, offline: false })
      }
      ws.onclose = () => this.disconnected()
    } catch {
      this.disconnected()
    }
  }

  private disconnected() {
    this.socket = undefined
    this.received = 0
    this.releasing = false
    this.releasedLease = ''
    this.cancel()
    const { session, snapshot } = this.screen
    this.publish({
      session,
      offline: true,
      snapshot: snapshot && { ...snapshot, live: false, owner: false, occupied: false },
    })
    if (!this.stopped) window.setTimeout(() => this.connect(), 1250)
  }

  private send(event: EventMessage) {
    if (this.sample?.manual && this.socket?.readyState === WebSocket.OPEN)
      this.socket.send(JSON.stringify(event))
  }

  toggleClaim() {
    if (this.sample?.owner) this.release()
    else if (this.sample?.live && !this.sample.occupied) this.send({ op: 'claim' })
  }

  hold() {
    if (!this.sample?.owner || this.releasing) return
    this.cancel()
    this.releasedLease = this.sample.lease
    this.send({ op: 'hold' })
    this.publish(this.screen)
  }

  stop() {
    if (this.stopped || !this.sample?.manual) return
    this.cancel()
    this.send({ op: 'stop' })
    this.stopped = true
    this.publish({
      ...this.screen,
      snapshot: { ...this.sample, stopped: true, owner: false, occupied: false, live: false },
    })
  }

  private cancel() {
    clearInterval(this.timer)
    this.active = undefined
  }

  private release() {
    if (!this.sample?.manual || this.stopped || this.releasing) return
    this.cancel()
    this.releasing = this.sample.owner
    this.send({ op: 'release' })
    this.publish(this.screen)
  }

  end(button?: HTMLButtonElement) {
    if (this.active && (!button || this.active.button === button)) this.hold()
  }

  private repeat() {
    if (!this.active || !this.sample) return
    if (!this.active.button.isConnected || this.active.button.disabled) return this.end()
    if (this.releasedLease) return
    // Only a still-depressed button can start a fresh stroke after a hold ack.
    if (!this.active.lease) this.active.lease = this.sample.lease
    if (
      !this.sample.owner ||
      !this.sample.live ||
      performance.now() - this.received > 120 ||
      this.sample.lease !== this.active.lease ||
      document.hidden ||
      this.socket?.bufferedAmount
    ) {
      this.release()
      return
    }
    this.send({
      op: 'jog',
      ...this.active.axis,
      lease: this.active.lease,
      pulse: this.sample.pulse,
    })
  }

  begin(button: HTMLButtonElement, axis: Axis) {
    if (this.active || !this.sample?.owner || this.releasing || this.stopped || button.disabled)
      return
    this.active = { button, axis, lease: this.releasedLease ? '' : this.sample.lease }
    this.timer = window.setInterval(() => this.repeat(), 50)
    this.repeat()
    this.publish(this.screen)
  }
}
