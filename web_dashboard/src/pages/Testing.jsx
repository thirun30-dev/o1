import { useEffect, useRef, useState } from 'react'
import { Encoders, Imu, Ranges } from '../components/Telemetry'
import { Card } from '../components/ui'
import { GEOMETRY as G } from '../robot'
import { bridge, peek, useStatus, useTopic } from '../ros/bridge'

const sleep = (ms) => new Promise((r) => setTimeout(r, ms))
const WHEEL_SPEED = 0.1 // m/s at the wheel for single-wheel tests

const MOTOR_TESTS = [
  { id: 'left', name: 'Left wheel forward', v: WHEEL_SPEED / 2, w: -WHEEL_SPEED / G.wheelSeparation },
  { id: 'right', name: 'Right wheel forward', v: WHEEL_SPEED / 2, w: WHEEL_SPEED / G.wheelSeparation },
  { id: 'fwd', name: 'Both forward', v: 0.1, w: 0 },
  { id: 'rev', name: 'Both reverse', v: -0.1, w: 0 },
  { id: 'ccw', name: 'Turn left on the spot', v: 0, w: 0.6 },
  { id: 'cw', name: 'Turn right on the spot', v: 0, w: -0.6 }
]

const expected = ({ v, w }) => [(v - (w * G.wheelSeparation) / 2) / G.wheelRadius, (v + (w * G.wheelSeparation) / 2) / G.wheelRadius]

function wheelVelocities() {
  const joints = peek('joints')
  if (!joints || Date.now() - joints.t > 500) return null
  const v = ['left_joint', 'right_joint'].map((n) => joints.msg.velocity?.[joints.msg.name.indexOf(n)])
  return v.every((x) => typeof x === 'number') ? v : null
}

const wheelOk = (measured, want) => Math.abs(want) < 0.05
  ? Math.abs(measured) < 0.3
  : Math.sign(measured) === Math.sign(want) && Math.abs(measured - want) <= 0.35 * Math.abs(want)

/** Collect messages of one topic for a few seconds. */
async function sample(key, ms) {
  const seen = []
  let last = peek(key)?.count || 0
  for (let t = 0; t < ms; t += 50) {
    await sleep(50)
    const entry = peek(key)
    if (entry && entry.count !== last) { last = entry.count; seen.push(entry.msg) }
  }
  return seen
}

const mean = (a) => a.reduce((s, x) => s + x, 0) / a.length
const norm = (v) => Math.hypot(v.x, v.y, v.z)

const tof = (side) => ({
  id: 'tof' + side, name: `ToF ${side.toLowerCase()}`, key: 'tof' + side, optional: true,
  check: (m) => [m.length >= 3, `${m.length} readings`]
})

const SENSOR_TESTS = [
  { id: 'scan', name: 'LiDAR', key: 'scan', check: (m) => {
    const s = m.at(-1)
    const n = s.ranges.filter((r) => r !== null && r > 0.05 && r <= s.range_max).length
    return [m.length >= 5 && n > 20, `${m.length} scans, ${n} valid points`]
  } },
  { id: 'imu', name: 'IMU (keep the robot still)', key: 'imu', check: (m) => {
    const g = mean(m.map((x) => norm(x.linear_acceleration)))
    const w = mean(m.map((x) => norm(x.angular_velocity)))
    return [m.length >= 10 && g > 8.8 && g < 10.8 && w < 0.1, `gravity ${g.toFixed(2)} m/s², gyro ${w.toFixed(3)} rad/s`]
  } },
  { id: 'mag', name: 'Magnetometer', key: 'mag', optional: true, check: (m) => {
    const f = mean(m.map((x) => norm(x.magnetic_field))) * 1e6
    return [f > 10 && f < 200, `field ${f.toFixed(0)} µT`]
  } },
  { id: 'joints', name: 'Encoders', key: 'joints', check: (m) => {
    const names = m.at(-1).name
    return [m.length >= 10 && names.includes('left_joint') && names.includes('right_joint'), `${m.length} updates, joints: ${names.join(', ')}`]
  } },
  { id: 'odom', name: 'Odometry', key: 'odom', check: (m) => [m.length >= 10, `${m.length} updates`] },
  tof('Front'), tof('Rear'), tof('Left'), tof('Right'),
  { id: 'battery', name: 'Battery monitor', key: 'battery', optional: true, check: (m) => {
    const b = m.at(-1)
    if (b.location === 'simulated') return [null, 'not fitted (value is simulated)']
    return [b.voltage > 22 && b.voltage < 29.5, `${b.voltage.toFixed(2)} V`]
  } }
]

function Badge({ result }) {
  if (!result) return <span className="tag muted">not run</span>
  const tone = { PASS: 'ok', FAIL: 'bad', 'NOT FITTED': 'muted', RUNNING: 'warning', STOPPED: 'warning' }[result.verdict]
  return <span className={'tag ' + tone}>{result.verdict}</span>
}

export default function Testing() {
  const status = useStatus()
  const state = useTopic('state')
  const nav = useTopic('navStatus')
  const [safe, setSafe] = useState(false)
  const [motor, setMotor] = useState({})
  const [sensor, setSensor] = useState({})
  const [running, setRunning] = useState(null)
  const abort = useRef(false)
  const alive = useRef(true)

  const navigating = nav?.status === 'NAVIGATING' || nav?.status === 'PLANNING'
  const blocked = status !== 'online' || !state ? 'Robot is not connected'
    : state.is_emergency_stop ? 'Emergency stop is active'
      : navigating ? 'A navigation goal is running' : null

  const halt = () => { abort.current = true; bridge.velocity(0, 0) }
  useEffect(() => { if (blocked) halt() }, [blocked])
  useEffect(() => {
    alive.current = true
    document.addEventListener('visibilitychange', halt)
    return () => { alive.current = false; document.removeEventListener('visibilitychange', halt); halt() }
  }, [])

  const runMotor = async (test) => {
    abort.current = false
    setRunning(test.id)
    setMotor((m) => ({ ...m, [test.id]: { verdict: 'RUNNING' } }))
    const samples = []
    for (let i = 0; i < 20 && !abort.current; i++) {
      bridge.velocity(test.v, test.w)
      await sleep(100)
      const v = wheelVelocities()
      if (i >= 8 && v) samples.push(v) // skip the spin-up
    }
    bridge.velocity(0, 0)
    setTimeout(() => bridge.velocity(0, 0), 100)
    if (!alive.current) return
    let result
    if (abort.current) result = { verdict: 'STOPPED', detail: 'Test was interrupted' }
    else if (samples.length < 3) result = { verdict: 'FAIL', detail: 'No encoder feedback on /joint_states' }
    else {
      const measured = [mean(samples.map((s) => s[0])), mean(samples.map((s) => s[1]))]
      const want = expected(test)
      result = {
        verdict: measured.every((m, i) => wheelOk(m, want[i])) ? 'PASS' : 'FAIL',
        detail: `measured L ${measured[0].toFixed(2)} / R ${measured[1].toFixed(2)} rad/s, expected L ${want[0].toFixed(2)} / R ${want[1].toFixed(2)}`
      }
    }
    setMotor((m) => ({ ...m, [test.id]: result }))
    setRunning(null)
  }

  const runSensors = async () => {
    setRunning('sensors')
    setSensor(Object.fromEntries(SENSOR_TESTS.map((t) => [t.id, { verdict: 'RUNNING' }])))
    await Promise.all(SENSOR_TESTS.map(async (t) => {
      const messages = await sample(t.key, 4000)
      let result
      if (!messages.length) result = { verdict: t.optional ? 'NOT FITTED' : 'FAIL', detail: 'no data received' }
      else {
        const [ok, detail] = t.check(messages)
        result = { verdict: ok === null ? 'NOT FITTED' : ok ? 'PASS' : 'FAIL', detail }
      }
      if (alive.current) setSensor((s) => ({ ...s, [t.id]: result }))
    }))
    if (alive.current) setRunning(null)
  }

  return (
    <div className="page">
      <div className="two">
        <Card title="Motor tests" tag={blocked ? 'locked' : 'ready'} tone={blocked ? 'warning' : 'ok'}>
          <p className="warn">The wheels will turn. Lift the drive wheels off the ground, or clear 1 m around the robot, and keep the stop button in reach.</p>
          <label className="check"><input type="checkbox" checked={safe} onChange={(e) => setSafe(e.target.checked)} /> The robot is safe to move</label>
          {blocked && <p className="hint">{blocked}.</p>}
          <ul className="list">
            {MOTOR_TESTS.map((t) => (
              <li key={t.id}>
                <div><b>{t.name}</b><small>{motor[t.id]?.detail || '2 second run at low speed'}</small></div>
                <Badge result={motor[t.id]} />
                <button disabled={!safe || Boolean(blocked) || Boolean(running)} onClick={() => runMotor(t)}>Run</button>
              </li>
            ))}
          </ul>
          <button className="danger wide" onClick={halt}>Stop motors</button>
        </Card>
        <Card title="Sensor tests">
          <button className="primary wide" disabled={status !== 'online' || Boolean(running)} onClick={runSensors}>
            {running === 'sensors' ? 'Sampling for 4 s…' : 'Run all sensor tests'}
          </button>
          <ul className="list">
            {SENSOR_TESTS.map((t) => (
              <li key={t.id}>
                <div><b>{t.name}</b><small>{sensor[t.id]?.detail || ''}</small></div>
                <Badge result={sensor[t.id]} />
              </li>
            ))}
          </ul>
        </Card>
      </div>
      <div className="grid">
        <Encoders />
        <Imu />
        <Ranges />
      </div>
    </div>
  )
}
