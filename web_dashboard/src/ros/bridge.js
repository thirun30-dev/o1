// Connection to the Optimus app server: access code, REST API and rosbridge protocol.
import { useEffect, useState, useSyncExternalStore } from 'react'

const TOPICS = {
  state: ['/amr/system_state', 'std_msgs/msg/String', 0],
  health: ['/amr/system_health', 'std_msgs/msg/String', 0],
  navStatus: ['/amr/navigation_status', 'std_msgs/msg/String', 0],
  locations: ['/amr/locations', 'std_msgs/msg/String', 0],
  maps: ['/amr/maps', 'std_msgs/msg/String', 0],
  mapResult: ['/amr/map_operation_result', 'std_msgs/msg/String', 0],
  pose: ['/amr/robot_pose', 'geometry_msgs/msg/PoseStamped', 100],
  amcl: ['/amcl_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped', 200],
  odom: ['/odom', 'nav_msgs/msg/Odometry', 100],
  odomFused: ['/odometry/filtered', 'nav_msgs/msg/Odometry', 200],
  joints: ['/joint_states', 'sensor_msgs/msg/JointState', 100],
  imu: ['/imu/data_raw', 'sensor_msgs/msg/Imu', 100],
  mag: ['/imu/mag', 'sensor_msgs/msg/MagneticField', 200],
  battery: ['/amr/battery_state', 'sensor_msgs/msg/BatteryState', 500],
  piImu: ['/amr/pi_imu/status', 'std_msgs/msg/String', 500],
  estopButton: ['/amr/estop_button', 'std_msgs/msg/Bool', 0],
  tofFront: ['/tof/front', 'sensor_msgs/msg/Range', 200],
  tofRear: ['/tof/rear', 'sensor_msgs/msg/Range', 200],
  tofLeft: ['/tof/left', 'sensor_msgs/msg/Range', 200],
  tofRight: ['/tof/right', 'sensor_msgs/msg/Range', 200],
  scan: ['/scan', 'sensor_msgs/msg/LaserScan', 150],
  map: ['/map', 'nav_msgs/msg/OccupancyGrid', 1500],
  plan: ['/plan', 'nav_msgs/msg/Path', 500]
}
const JSON_STRINGS = new Set(['state', 'health', 'navStatus', 'locations', 'maps', 'mapResult', 'piImu'])
const KEY_BY_TOPIC = Object.fromEntries(Object.entries(TOPICS).map(([key, [topic]]) => [topic, key]))

const data = {}        // key -> { msg, t, count }
const listeners = new Set()
const emit = () => listeners.forEach((fn) => fn())
let version = 0
let pending = false
function changed() {
  if (pending) return
  pending = true
  setTimeout(() => { pending = false; version += 1; emit() }, 80)
}
// Re-evaluate staleness even when nothing arrives.
setInterval(() => { version += 1; emit() }, 500)

let ws = null
let status = 'offline'   // offline | connecting | online
let session = null       // { base, token }
let retry = null
let attempt = 0
let seq = 0
const calls = new Map()
const advertised = new Set()

function send(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) { ws.send(JSON.stringify(obj)); return true }
  return false
}

function openSocket() {
  clearTimeout(retry)
  if (!session) return
  status = 'connecting'; changed()
  const url = session.base.replace(/^http/, 'ws') + '/ws?token=' + encodeURIComponent(session.token)
  const socket = new WebSocket(url)
  ws = socket
  socket.onopen = () => {
    status = 'online'; attempt = 0; advertised.clear()
    for (const [topic, type, throttle] of Object.values(TOPICS)) {
      send({ op: 'subscribe', topic, type, throttle_rate: throttle, queue_length: 1 })
    }
    changed()
  }
  socket.onmessage = (event) => {
    let m
    try { m = JSON.parse(event.data) } catch { return }
    if (m.op === 'publish') {
      const key = KEY_BY_TOPIC[m.topic]
      if (!key) return
      let msg = m.msg
      if (JSON_STRINGS.has(key)) { try { msg = JSON.parse(msg.data) } catch { return } }
      data[key] = { msg, t: Date.now(), count: (data[key]?.count || 0) + 1 }
      changed()
    } else if (m.op === 'service_response') {
      const call = calls.get(m.id)
      if (!call) return
      calls.delete(m.id)
      clearTimeout(call.timer)
      if (m.result === false) call.reject(new Error(String(m.values)))
      else call.resolve(m.values)
    }
  }
  socket.onclose = () => {
    if (ws !== socket) return
    status = 'offline'
    for (const call of calls.values()) { clearTimeout(call.timer); call.reject(new Error('Connection lost')) }
    calls.clear()
    for (const key of Object.keys(data)) delete data[key]
    changed()
    if (session) retry = setTimeout(openSocket, Math.min(1000 * 2 ** attempt++, 10000))
  }
}

export function normalizeBase(input) {
  let s = (input || '').trim().replace(/\/+$/, '')
  if (!s) return ''
  const bare = !/^https?:\/\//.test(s)
  if (bare) s = 'http://' + s
  const url = new URL(s)
  if (bare && !url.port) url.port = '8080'
  return url.origin
}

export async function api(path, options = {}, creds = session) {
  const controller = new AbortController()
  const timer = setTimeout(() => controller.abort(), options.timeout || 5000)
  try {
    const res = await fetch(creds.base + path, {
      ...options,
      signal: controller.signal,
      headers: { Authorization: 'Bearer ' + (creds.token || ''), 'Content-Type': 'application/json' }
    })
    const body = await res.json()
    if (!res.ok) throw new Error(body.error || `HTTP ${res.status}`)
    return body
  } finally { clearTimeout(timer) }
}

export const bridge = {
  connect(base, token) { this.disconnect(); session = { base, token }; openSocket() },
  disconnect() {
    session = null; clearTimeout(retry)
    const socket = ws; ws = null
    if (socket) socket.close()
    status = 'offline'
    for (const key of Object.keys(data)) delete data[key]
    changed()
  },
  get session() { return session },
  get status() { return status },
  forget(key) { delete data[key]; changed() },
  resubscribe(key) {
    const [topic, type, throttle] = TOPICS[key]
    send({ op: 'unsubscribe', topic })
    send({ op: 'subscribe', topic, type, throttle_rate: throttle, queue_length: 1 })
  },
  publish(topic, type, msg) {
    if (!advertised.has(topic)) { if (send({ op: 'advertise', topic, type })) advertised.add(topic) }
    return send({ op: 'publish', topic, msg })
  },
  call(service, type, args = {}, timeout = 30000) {
    return new Promise((resolve, reject) => {
      const id = 'call' + ++seq
      const timer = setTimeout(() => { calls.delete(id); reject(new Error(`${service} timed out`)) }, timeout)
      calls.set(id, { resolve, reject, timer })
      if (!send({ op: 'call_service', id, service, type, args })) {
        clearTimeout(timer); calls.delete(id); reject(new Error('Not connected'))
      }
    })
  },
  // Convenience wrappers
  velocity(linear, angular) {
    return this.publish('/cmd_vel', 'geometry_msgs/msg/Twist',
      { linear: { x: linear, y: 0, z: 0 }, angular: { x: 0, y: 0, z: angular } })
  },
  command(payload) {
    return this.publish('/amr/command', 'std_msgs/msg/String', { data: JSON.stringify(payload) })
  },
  locationCommand(payload) {
    return this.publish('/amr/location_command', 'std_msgs/msg/String', { data: JSON.stringify(payload) })
  },
  speedLimit(metresPerSecond) {
    return this.publish('/speed_limit', 'nav2_msgs/msg/SpeedLimit',
      { percentage: false, speed_limit: metresPerSecond })
  }
}

export const peek = (key) => data[key]

const subscribe = (fn) => { listeners.add(fn); return () => listeners.delete(fn) }

export function useStatus() {
  return useSyncExternalStore(subscribe, () => status)
}

/** Latest message, or null when none arrived within maxAge ms (0 = never expires). */
export function useTopic(key, maxAge = 2000) {
  return useSyncExternalStore(subscribe, () => {
    const entry = data[key]
    if (!entry || (maxAge && Date.now() - entry.t > maxAge)) return null
    return entry.msg
  })
}

/** Poll a REST endpoint while mounted. */
export function usePoll(path, interval) {
  const [state, setState] = useState({ data: null, error: null })
  useEffect(() => {
    let alive = true
    const load = () => session && api(path).then(
      (d) => alive && setState({ data: d, error: null }),
      (e) => alive && setState({ data: null, error: e.message }))
    load()
    const timer = setInterval(load, interval)
    return () => { alive = false; clearInterval(timer) }
  }, [path, interval])
  return state
}

export function yawOf(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
}

export function robotPose() {
  const p = data.pose
  if (!p || Date.now() - p.t > 2000) return null
  const { position, orientation } = p.msg.pose
  return { x: position.x, y: position.y, yaw: yawOf(orientation), frame: p.msg.header.frame_id }
}

export function useVersion() {
  return useSyncExternalStore(subscribe, () => version)
}
