// Live readouts. A value is shown only while its topic is fresh.
import { GEOMETRY as G } from '../robot'
import { usePoll, useTopic, yawOf } from '../ros/bridge'
import { Card, Value, deg, fmt } from './ui'

const live = (msg) => (msg ? ['live', 'ok'] : ['no data', 'muted'])
const TONE = { OK: 'ok', WARNING: 'warning', ERROR: 'bad' }

export function Odometry() {
  const odom = useTopic('odom')
  const fused = useTopic('odomFused')
  const [tag, tone] = live(odom)
  const p = odom?.pose.pose
  return (
    <Card title="Odometry" tag={tag} tone={tone}>
      <div className="values">
        <Value label="X" value={fmt(p?.position.x)} unit="m" />
        <Value label="Y" value={fmt(p?.position.y)} unit="m" />
        <Value label="Heading" value={fmt(p && deg(yawOf(p.orientation)), 1)} unit="°" />
        <Value label="Linear velocity" value={fmt(odom?.twist.twist.linear.x)} unit="m/s" />
        <Value label="Angular velocity" value={fmt(odom?.twist.twist.angular.z)} unit="rad/s" />
        <Value label="Fused heading (EKF)" value={fmt(fused && deg(yawOf(fused.pose.pose.orientation)), 1)} unit="°" />
      </div>
    </Card>
  )
}

export function Encoders() {
  const joints = useTopic('joints')
  const [tag, tone] = live(joints)
  const wheel = (name, key) => {
    const i = joints ? joints.name.indexOf(name) : -1
    return i < 0 ? null : joints[key]?.[i] ?? null
  }
  return (
    <Card title="Wheel encoders" tag={tag} tone={tone}>
      <table>
        <thead><tr><th>Wheel</th><th>Counts</th><th>Angle (rad)</th><th>RPM</th></tr></thead>
        <tbody>
          {[['Left', 'left_joint'], ['Right', 'right_joint']].map(([label, name]) => {
            const pos = wheel(name, 'position'), vel = wheel(name, 'velocity')
            return (
              <tr key={name}>
                <td>{label}</td>
                <td>{pos === null ? '—' : Math.round((pos / (2 * Math.PI)) * G.encoderCpr)}</td>
                <td>{fmt(pos)}</td>
                <td>{fmt(vel === null ? null : (vel * 60) / (2 * Math.PI), 1)}</td>
              </tr>
            )
          })}
        </tbody>
      </table>
      <p className="hint">Counts are calculated from the joint angle at {G.encoderCpr} counts per revolution.</p>
    </Card>
  )
}

export function Imu() {
  const imu = useTopic('imu')
  const mag = useTopic('mag')
  const [tag, tone] = live(imu)
  const a = imu?.linear_acceleration, w = imu?.angular_velocity
  const m = mag?.magnetic_field
  const roll = a ? deg(Math.atan2(a.y, a.z)) : null
  const pitch = a ? deg(Math.atan2(-a.x, Math.hypot(a.y, a.z))) : null
  return (
    <Card title="IMU (MPU9250)" tag={tag} tone={tone}>
      <table>
        <thead><tr><th></th><th>X</th><th>Y</th><th>Z</th></tr></thead>
        <tbody>
          <tr><td>Accel (m/s²)</td><td>{fmt(a?.x)}</td><td>{fmt(a?.y)}</td><td>{fmt(a?.z)}</td></tr>
          <tr><td>Gyro (rad/s)</td><td>{fmt(w?.x, 3)}</td><td>{fmt(w?.y, 3)}</td><td>{fmt(w?.z, 3)}</td></tr>
          <tr><td>Magnet (µT)</td><td>{fmt(m && m.x * 1e6, 1)}</td><td>{fmt(m && m.y * 1e6, 1)}</td><td>{fmt(m && m.z * 1e6, 1)}</td></tr>
        </tbody>
      </table>
      <div className="values">
        <Value label="Roll (from accel)" value={fmt(roll, 1)} unit="°" />
        <Value label="Pitch (from accel)" value={fmt(pitch, 1)} unit="°" />
      </div>
    </Card>
  )
}

export function Power() {
  const battery = useTopic('battery', 3000)
  const { data: pi, error } = usePoll('/api/pi', 2000)
  const real = battery && battery.location !== 'simulated'
  const under = pi?.throttled?.undervoltage_now
  return (
    <Card title="Power supply" tag={under ? 'UNDERVOLTAGE' : pi ? 'live' : 'no data'} tone={under ? 'bad' : pi ? 'ok' : 'muted'}>
      <div className="values">
        <Value label="Battery pack" value={real ? fmt(battery.voltage) : '—'} unit="V" />
        <Value label="Pi 5 V input" value={fmt(pi?.input_5v)} unit="V" />
        <Value label="Pi CPU temperature" value={fmt(pi?.cpu_temp, 1)} unit="°C" />
        <Value label="Undervoltage since boot" value={pi?.throttled ? (pi.throttled.undervoltage_since_boot ? 'YES' : 'no') : '—'} />
      </div>
      {battery && !real && <p className="warn">No battery monitor detected. The robot software is sending a simulated battery value, so it is hidden.</p>}
      {error && <p className="warn">Pi telemetry: {error}</p>}
      {pi && !pi.is_pi && <p className="warn">The app server is not running on a Raspberry Pi ({pi.hostname}), so Pi rail voltages are unavailable.</p>}
      {pi?.is_pi && !pi.rails.length && <p className="warn">Rail voltages need the vcgencmd tool and access to it (see README).</p>}
      {pi?.rails.length > 0 && (
        <details>
          <summary>Pi 5 board rails ({pi.rails.length})</summary>
          <table>
            <thead><tr><th>Rail</th><th>Volts</th><th>Amps</th></tr></thead>
            <tbody>{pi.rails.map((r) => <tr key={r.name}><td>{r.name}</td><td>{fmt(r.volts, 3)}</td><td>{fmt(r.amps, 3)}</td></tr>)}</tbody>
          </table>
        </details>
      )}
    </Card>
  )
}

export function Ranges() {
  const front = useTopic('tofFront'), rear = useTopic('tofRear'), left = useTopic('tofLeft'), right = useTopic('tofRight')
  const scan = useTopic('scan')
  const valid = scan?.ranges.filter((r) => r !== null && r > 0.05 && r <= scan.range_max) || []
  return (
    <Card title="Distance sensors" tag={scan ? 'LiDAR live' : 'no LiDAR'} tone={scan ? 'ok' : 'muted'}>
      <div className="values">
        <Value label="LiDAR points" value={scan ? String(valid.length) : '—'} />
        <Value label="Nearest obstacle" value={fmt(valid.length ? Math.min(...valid) : null)} unit="m" />
        {[['front', front], ['rear', rear], ['left', left], ['right', right]].map(([name, msg]) => (
          <Value key={name} label={`ToF ${name}`} value={msg ? (msg.range === null || msg.range >= msg.max_range ? 'clear' : fmt(msg.range)) : '—'}
            unit={msg && msg.range !== null && msg.range < msg.max_range ? 'm' : ''} />
        ))}
      </div>
    </Card>
  )
}

export function Health() {
  const health = useTopic('health', 3000)
  return (
    <Card title="System health" tag={health?.overall || 'no data'} tone={health ? TONE[health.overall] : 'muted'}>
      <ul className="health">
        {health && Object.entries(health.components).map(([name, c]) => (
          <li key={name}>
            <span className={'dot ' + (c.running === false && c.status === 'OK' ? 'muted' : TONE[c.status])} />
            <b>{name.replaceAll('_', ' ')}</b>
            <span>{c.message}</span>
          </li>
        ))}
      </ul>
      {!health && <p className="empty">Waiting for the system manager.</p>}
    </Card>
  )
}
