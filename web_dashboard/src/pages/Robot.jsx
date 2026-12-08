import RobotScene from '../components/RobotScene'
import { Encoders, Health, Imu, Odometry, Power, Ranges } from '../components/Telemetry'
import { Card } from '../components/ui'
import { usePoll, useTopic } from '../ros/bridge'

const SENSORS = [
  { name: 'RPLIDAR A1M8', link: 'USB (CP2102)', topic: '/scan', key: 'scan' },
  { name: 'MPU9250 IMU', link: 'Pi I2C, 0x68', topic: '/imu/data_raw', key: 'imu' },
  { name: 'Magnetometer', link: 'inside MPU9250', topic: '/imu/mag', key: 'mag' },
  { name: 'Wheel encoders', link: 'ZLAC8015D RS-485', topic: '/joint_states', key: 'joints' },
  { name: 'ToF front', link: 'Sensor hub (USB)', topic: '/tof/front', key: 'tofFront' },
  { name: 'ToF rear', link: 'Sensor hub (USB)', topic: '/tof/rear', key: 'tofRear' },
  { name: 'ToF left', link: 'Sensor hub (USB)', topic: '/tof/left', key: 'tofLeft' },
  { name: 'ToF right', link: 'Sensor hub (USB)', topic: '/tof/right', key: 'tofRight' }
]

const SPECS = [
  ['Name', 'Optimus'], ['Computer', 'Raspberry Pi 5'], ['Software', 'Ubuntu 24.04 · ROS 2 Jazzy'],
  ['Body', '600 × 400 × 300 mm'], ['Wheels', '131 mm diameter, 265 mm apart'],
  ['Motors', '2 × ZLTECH hub motors, ZLAC8015D driver'], ['Battery', '25.6 V, 15 Ah, 20 A BMS'],
  ['Speed limits', '0.5 m/s, 1.0 rad/s'], ['Navigation', 'SLAM Toolbox, AMCL, Nav2']
]

function SensorRow({ sensor }) {
  const msg = useTopic(sensor.key)
  return (
    <tr>
      <td>{sensor.name}</td>
      <td>{sensor.link}</td>
      <td><code>{sensor.topic}</code></td>
      <td><span className={'dot ' + (msg ? 'ok pulse' : 'muted')} /> {msg ? 'updating' : 'no data'}</td>
    </tr>
  )
}

export default function Robot() {
  const { data: pi } = usePoll('/api/pi', 3000)
  return (
    <div className="page">
      <div className="workspace">
        <div className="stage-card">
          <RobotScene mode="twin" />
          <p className="callout">Live twin: the wheels turn with the encoders and the blue points are the current laser scan.</p>
        </div>
        <div className="side">
          <Card title="Robot details">
            <table><tbody>{SPECS.map(([k, v]) => <tr key={k}><th>{k}</th><td>{v}</td></tr>)}</tbody></table>
          </Card>
          <Card title="On-board computer" tag={pi ? 'live' : 'no data'} tone={pi ? 'ok' : 'muted'}>
            <table><tbody>
              <tr><th>Host</th><td>{pi?.hostname || '—'}</td></tr>
              <tr><th>Model</th><td>{pi?.model || '—'}</td></tr>
              <tr><th>CPU load (1 min)</th><td>{pi?.load?.toFixed(2) ?? '—'}</td></tr>
              <tr><th>Memory used</th><td>{pi?.mem_used_pct != null ? pi.mem_used_pct.toFixed(0) + ' %' : '—'}</td></tr>
              <tr><th>Wi-Fi signal</th><td>{pi?.wifi_dbm != null ? pi.wifi_dbm + ' dBm' : '—'}</td></tr>
              <tr><th>Uptime</th><td>{pi?.uptime_s != null ? (pi.uptime_s / 3600).toFixed(1) + ' h' : '—'}</td></tr>
            </tbody></table>
          </Card>
        </div>
      </div>
      <Card title="Sensors">
        <div className="scroll">
          <table>
            <thead><tr><th>Sensor</th><th>Connection</th><th>Topic</th><th>State</th></tr></thead>
            <tbody>{SENSORS.map((s) => <SensorRow key={s.key} sensor={s} />)}</tbody>
          </table>
        </div>
      </Card>
      <div className="grid">
        <Health />
        <Ranges />
        <Power />
        <Odometry />
        <Imu />
        <Encoders />
      </div>
    </div>
  )
}
