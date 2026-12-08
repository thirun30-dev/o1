import { useEffect, useRef, useState } from 'react'
import { SPEED_MODES } from '../robot'
import { bridge, useStatus, useTopic } from '../ros/bridge'
import { Card, fmt } from './ui'

const KEYS = { w: [0, 1], arrowup: [0, 1], s: [0, -1], arrowdown: [0, -1], a: [-1, 0], arrowleft: [-1, 0], d: [1, 0], arrowright: [1, 0] }

/** Speed mode selector, touch joystick and WASD keys. Motion stops on release. */
export default function Drive({ speed, setSpeed }) {
  const mode = SPEED_MODES.find((m) => m.id === speed)
  const status = useStatus()
  const state = useTopic('state')
  const blocked = status !== 'online' || !state || state.is_emergency_stop
  const navigating = Boolean(state?.active_processes?.navigation)
  const [knob, setKnob] = useState([0, 0])
  const input = useRef({ x: 0, y: 0 })
  const timer = useRef(null)
  const limits = useRef(mode)
  limits.current = mode
  const blockedRef = useRef(blocked)
  blockedRef.current = blocked

  const stop = () => {
    input.current = { x: 0, y: 0 }
    setKnob([0, 0])
    if (timer.current) {
      clearInterval(timer.current)
      timer.current = null
      bridge.velocity(0, 0)
      setTimeout(() => bridge.velocity(0, 0), 60)
    }
  }
  const drive = (x, y) => {
    input.current = { x, y }
    setKnob([x, y])
    const send = () => bridge.velocity(input.current.y * limits.current.linear, -input.current.x * limits.current.angular)
    if (!timer.current) {
      send()
      timer.current = setInterval(send, 100) // drivetrain stops if this pauses for 0.5 s
    }
  }

  useEffect(() => { if (blocked) stop() }, [blocked])
  // Also tell Nav2 about the selected top speed.
  useEffect(() => { if (navigating) bridge.speedLimit(mode.linear) }, [mode, navigating])

  useEffect(() => {
    const held = new Set()
    const apply = () => {
      let x = 0, y = 0
      held.forEach((k) => { x += KEYS[k][0]; y += KEYS[k][1] })
      if (x || y) drive(Math.sign(x), Math.sign(y))
      else stop()
    }
    const onKey = (e) => {
      const k = e.key.toLowerCase()
      if (/INPUT|TEXTAREA|SELECT/.test(e.target.tagName)) return
      if (k === ' ') { held.clear(); return stop() }
      if (!KEYS[k]) return
      if (e.type === 'keyup') held.delete(k)
      else if (!blockedRef.current) { e.preventDefault(); held.add(k) }
      else return
      apply()
    }
    const halt = () => { held.clear(); stop() }
    window.addEventListener('keydown', onKey)
    window.addEventListener('keyup', onKey)
    window.addEventListener('blur', halt)
    document.addEventListener('visibilitychange', halt)
    return () => {
      halt()
      window.removeEventListener('keydown', onKey)
      window.removeEventListener('keyup', onKey)
      window.removeEventListener('blur', halt)
      document.removeEventListener('visibilitychange', halt)
    }
  }, [])

  const point = (e) => {
    const r = e.currentTarget.getBoundingClientRect()
    const x = ((e.clientX - r.left) / r.width) * 2 - 1
    const y = 1 - ((e.clientY - r.top) / r.height) * 2
    const length = Math.max(1, Math.hypot(x, y))
    drive(x / length, y / length)
  }

  return (
    <Card title="Drive" tag={blocked ? 'locked' : 'WASD or joystick'}>
      <div className="segmented" role="group" aria-label="Speed mode">
        {SPEED_MODES.map((m) => (
          <button key={m.id} className={m.id === speed ? 'on' : ''} onClick={() => setSpeed(m.id)}>
            {m.label}<small>{m.linear} m/s</small>
          </button>
        ))}
      </div>
      <div className={'joystick' + (blocked ? ' off' : '')}
        onPointerDown={(e) => { if (!blocked) { e.currentTarget.setPointerCapture(e.pointerId); point(e) } }}
        onPointerMove={(e) => timer.current && e.currentTarget.hasPointerCapture(e.pointerId) && point(e)}
        onPointerUp={stop} onPointerCancel={stop} onLostPointerCapture={stop}>
        <div className="knob" style={{ left: `${50 + knob[0] * 33}%`, top: `${50 - knob[1] * 33}%` }} />
      </div>
      <p className="hint">Command: {fmt(knob[1] * mode.linear)} m/s, {fmt(-knob[0] * mode.angular)} rad/s</p>
    </Card>
  )
}
