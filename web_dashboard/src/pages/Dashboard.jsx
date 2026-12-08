import { useEffect, useRef, useState } from 'react'
import Drive from '../components/Drive'
import MapView from '../components/MapView'
import RobotScene from '../components/RobotScene'
import { Encoders, Imu, Odometry, Power } from '../components/Telemetry'
import { Card, Value, deg, fmt, useAction, useToast } from '../components/ui'
import { bridge, peek, robotPose, useTopic } from '../ros/bridge'

const TABS = [['mapping', '1 · Mapping'], ['localize', '2 · Localize'], ['navigate', '3 · Navigate']]
const setMode = (mode, map = '') => bridge.call('/amr/set_mode', 'optimus_bot/srv/SetMode', { mode, map_name: map })
const trigger = (name) => bridge.call(name, 'std_srvs/srv/Trigger')

function MappingPanel() {
  const state = useTopic('state')
  const maps = useTopic('maps', 6000)
  const [name, setName] = useState('warehouse_main')
  const [busy, setBusy] = useState(false)
  const act = useAction()
  const mapping = state?.state === 'MAPPING'
  const valid = /^[A-Za-z0-9_-]+$/.test(name)

  const run = async (fn) => { setBusy(true); await fn(); setBusy(false) }

  return (
    <Card title="Live mapping" tag={state?.state || 'no data'} tone={mapping ? 'ok' : 'muted'}>
      <div className="row">
        <button className="primary" disabled={busy || !state || mapping}
          onClick={() => run(async () => { bridge.forget('map'); await act(setMode('MAPPING'), 'Mapping started') })}>Start mapping</button>
        <button disabled={busy || !mapping} onClick={() => run(() => act(setMode('READY'), 'Mapping stopped'))}>Stop</button>
        <button disabled={busy || !mapping} onClick={() => {
          if (window.confirm('Discard the current map and start again? Unsaved mapping is lost.')) {
            run(async () => { bridge.forget('map'); await act(trigger('/amr/reset_mapping')) })
          }
        }}>Reset</button>
      </div>
      <label>Map name
        <input value={name} onChange={(e) => setName(e.target.value)} />
      </label>
      <button className="primary" disabled={busy || !valid || !peek('map')}
        onClick={() => {
          if (maps?.includes(name) && !window.confirm(`Overwrite the saved map "${name}"?`)) return
          run(() => act(bridge.call('/amr/map_operation', 'optimus_bot/srv/MapOperation', { operation: 'save_map', map_name: name })))
        }}>{busy ? 'Working…' : 'Save map'}</button>
      {!valid && <p className="warn">Use letters, numbers, _ and - only.</p>}
      <p className="hint">Saved maps: {maps?.length ? maps.join(', ') : '—'}</p>
    </Card>
  )
}

function Uncertainty() {
  const amcl = useTopic('amcl', 0)
  const c = amcl?.pose.covariance
  const position = c ? Math.sqrt(Math.max(0, c[0]) + Math.max(0, c[7])) : null
  const heading = c ? deg(Math.sqrt(Math.max(0, c[35]))) : null
  return (
    <div className="values">
      <Value label="Position uncertainty (AMCL)" value={position === null ? '—' : '±' + fmt(position * 100, 1)} unit="cm" />
      <Value label="Heading uncertainty" value={heading === null ? '—' : '±' + fmt(heading, 1)} unit="°" />
    </div>
  )
}

function LocalizePanel({ tool, setTool, pick, clearPick }) {
  const state = useTopic('state')
  const maps = useTopic('maps', 6000)
  const [map, setMap] = useState('')
  const [busy, setBusy] = useState(false)
  const act = useAction()
  const chosen = map || state?.active_map || maps?.[0] || ''
  const running = Boolean(state?.active_processes?.localization)

  const run = async (fn) => { setBusy(true); await fn(); setBusy(false) }

  return (
    <Card title="AMCL localization" tag={running ? 'running' : 'stopped'} tone={running ? 'ok' : 'muted'}>
      <label>Map
        <select value={chosen} onChange={(e) => setMap(e.target.value)}>
          {(maps || []).map((m) => <option key={m}>{m}</option>)}
        </select>
      </label>
      <div className="row">
        <button className="primary" disabled={busy || !chosen}
          onClick={() => run(async () => { bridge.forget('map'); bridge.forget('amcl'); await act(setMode('LOCALIZATION', chosen), 'Localization started') })}>
          {busy ? 'Starting…' : 'Start localization'}
        </button>
        <button disabled={busy || !running} onClick={() => run(() => act(setMode('READY'), 'Stopped'))}>Stop</button>
      </div>
      <button className={tool === 'pose' ? 'on' : ''} disabled={!running} onClick={() => { clearPick(); setTool(tool === 'pose' ? null : 'pose') }}>
        2D pose estimate
      </button>
      {tool === 'pose' && <p className="hint">Press on the map where the robot is, drag towards where it faces.</p>}
      {pick?.kind === 'pose' && (
        <div className="row">
          <button className="primary" onClick={async () => {
            if (await act(bridge.call('/amr/set_initial_pose', 'optimus_bot/srv/SetInitialPose', { x: pick.x, y: pick.y, yaw: pick.yaw }))) clearPick()
          }}>Apply estimate ({fmt(pick.x)}, {fmt(pick.y)}, {fmt(deg(pick.yaw), 0)}°)</button>
          <button onClick={clearPick}>Discard</button>
        </div>
      )}
      <Uncertainty />
      <p className="hint">Check that the blue laser points sit on the red walls. Nav2 starts by itself once AMCL accepts the pose.</p>
    </Card>
  )
}

function Waypoints({ canGo, onGo, pick, tool, setTool, clearPick }) {
  const locations = useTopic('locations', 4000)
  const state = useTopic('state')
  const [name, setName] = useState('')
  const toast = useToast()
  const valid = /^[A-Za-z0-9 _-]*[A-Za-z0-9][A-Za-z0-9 _-]*$/.test(name)

  const save = (atPick) => {
    const pose = atPick ? pick : robotPose()
    if (!pose || (!atPick && pose.frame !== 'map')) return toast('No pose in the map frame yet. Localize first.', 'bad')
    if (locations?.some((l) => l.name.toLowerCase() === name.trim().toLowerCase()) && !window.confirm(`Replace waypoint "${name.trim()}"?`)) return
    const sent = bridge.locationCommand({ action: 'save_location', name: name.trim(), type: 'waypoint', use_current_pose: false, x: pose.x, y: pose.y, yaw: pose.yaw })
    if (!sent) return toast('Not connected', 'bad')
    toast(`Saving "${name.trim()}"`, 'ok')
    setName('')
    clearPick()
  }

  return (
    <Card title="Waypoints" tag={locations ? String(locations.length) : 'no data'}>
      <label>Name
        <input value={name} onChange={(e) => setName(e.target.value)} placeholder="Shelf 1" maxLength={40} />
      </label>
      <div className="row">
        <button disabled={!valid} onClick={() => save(false)}>Save robot pose</button>
        <button className={tool === 'waypoint' ? 'on' : ''} onClick={() => { clearPick(); setTool(tool === 'waypoint' ? null : 'waypoint') }}>Pick on map</button>
      </div>
      {pick?.kind === 'waypoint' && <button className="primary" disabled={!valid} onClick={() => save(true)}>{valid ? 'Save picked point' : 'Enter a name first'}</button>}
      <ul className="list">
        {(locations || []).map((w) => {
          const here = !state?.active_map || w.map === state.active_map
          return (
            <li key={w.id}>
              <div><b>{w.name}</b><small>{fmt(w.x)}, {fmt(w.y)} · {fmt(deg(w.yaw), 0)}° · {w.map}</small></div>
              {onGo && <button className="primary" disabled={!canGo || !here} onClick={() => onGo(w)}>Go</button>}
              <button aria-label={`Delete ${w.name}`} onClick={() => window.confirm(`Delete waypoint "${w.name}"?`) && bridge.locationCommand({ action: 'delete_location', name: w.name })}>Delete</button>
            </li>
          )
        })}
      </ul>
    </Card>
  )
}

function NavigatePanel({ goal, result, canGo, onGo, tool, setTool, pick, clearPick }) {
  const state = useTopic('state')
  const nav = useTopic('navStatus')
  const act = useAction()
  const active = nav?.status === 'NAVIGATING' || nav?.status === 'PLANNING'
  return (
    <Card title="Nav2" tag={nav?.status || 'no data'} tone={nav?.status === 'SUCCEEDED' ? 'ok' : nav?.status === 'FAILED' ? 'bad' : 'muted'}>
      {!state?.active_processes?.navigation && <p className="warn">Nav2 is not running. Localize the robot first.</p>}
      <div className="row">
        <button className={tool === 'goal' ? 'on' : ''} disabled={!canGo} onClick={() => { clearPick(); setTool(tool === 'goal' ? null : 'goal') }}>Set goal on map</button>
        <button className="danger" disabled={!active} onClick={() => act(trigger('/amr/cancel_navigation'))}>Cancel goal</button>
      </div>
      {pick?.kind === 'goal' && (
        <div className="row">
          <button className="primary" disabled={!canGo} onClick={() => { onGo(pick); clearPick() }}>Drive to ({fmt(pick.x)}, {fmt(pick.y)})</button>
          <button onClick={clearPick}>Discard</button>
        </div>
      )}
      <div className="values">
        <Value label="Target" value={nav?.target || goal?.name || '—'} />
        <Value label="Distance left" value={active ? fmt(nav.distance_remaining) : '—'} unit="m" />
        <Value label="Arrival error" value={result ? fmt(result.position * 100, 1) : '—'} unit="cm" />
        <Value label="Heading error" value={result ? fmt(result.heading, 1) : '—'} unit="°" />
      </div>
      <Uncertainty />
      <p className="hint">Arrival error compares the goal with the pose AMCL estimates, not a tape-measured position.</p>
    </Card>
  )
}

export default function Dashboard({ speed, setSpeed }) {
  const [tab, setTab] = useState('mapping')
  const [view, setView] = useState('2d')
  const [tool, setTool] = useState(null)
  const [pick, setPick] = useState(null)
  const [goal, setGoal] = useState(null)
  const [result, setResult] = useState(null)
  const previousNav = useRef(null)
  const state = useTopic('state')
  const nav = useTopic('navStatus')
  const locations = useTopic('locations', 4000)
  const toast = useToast()
  const canGo = Boolean(state?.active_processes?.navigation) && !state.is_emergency_stop

  const clearPick = () => setPick(null)
  const choose = (next) => { setTab(next); setTool(null); setPick(null) }

  // The latched map can be missed if it was published before rosbridge subscribed.
  useEffect(() => {
    if (!['MAPPING', 'LOCALIZATION', 'NAVIGATION'].includes(state?.state)) return
    const timer = setInterval(() => { if (!peek('map')) bridge.resubscribe('map') }, 4000)
    return () => clearInterval(timer)
  }, [state?.state])

  const go = (target) => {
    const sent = target.name
      ? bridge.locationCommand({ action: 'navigate_to_location', name: target.name })
      : bridge.command({ action: 'navigate_to_pose', x: target.x, y: target.y, yaw: target.yaw })
    if (!sent) return toast('Not connected', 'bad')
    setGoal({ name: target.name || 'Map point', x: target.x, y: target.y, yaw: target.yaw })
    setResult(null)
    previousNav.current = null
    toast(`Goal sent: ${target.name || 'map point'}`, 'ok')
  }

  useEffect(() => {
    if (!nav) return
    const before = previousNav.current
    previousNav.current = nav.status
    if (nav.status === 'SUCCEEDED' && (before === 'NAVIGATING' || before === 'PLANNING') && goal) {
      const pose = robotPose()
      if (pose?.frame === 'map') {
        const d = pose.yaw - goal.yaw
        setResult({ position: Math.hypot(pose.x - goal.x, pose.y - goal.y), heading: Math.abs(deg(Math.atan2(Math.sin(d), Math.cos(d)))) })
      }
    }
  }, [nav?.status])

  const waypoints = (locations || []).filter((w) => !state?.active_map || w.map === state.active_map)
  const shared = { tool, setTool, pick, clearPick }

  return (
    <div className="dashboard">
      <div className="segmented tabs" role="tablist">
        {TABS.map(([id, label]) => <button key={id} role="tab" aria-selected={tab === id} className={tab === id ? 'on' : ''} onClick={() => choose(id)}>{label}</button>)}
      </div>
      <div className="workspace">
        <div className="stage-card">
          {view === '2d'
            ? <MapView tool={tool} marker={pick || (tab === 'navigate' ? goal : null)} waypoints={tab === 'mapping' ? [] : waypoints} showPlan={tab === 'navigate'}
                onPick={(p) => setPick({ ...p, kind: tool })} />
            : <RobotScene mode="world" />}
          <div className="view-toggle">
            <button className={view === '2d' ? 'on' : ''} onClick={() => setView('2d')}>2D</button>
            <button className={view === '3d' ? 'on' : ''} onClick={() => { setView('3d'); setTool(null) }}>3D</button>
          </div>
        </div>
        <div className="side">
          {tab === 'mapping' && <MappingPanel />}
          {tab === 'localize' && <><LocalizePanel {...shared} /><Waypoints {...shared} /></>}
          {tab === 'navigate' && <><NavigatePanel goal={goal} result={result} canGo={canGo} onGo={go} {...shared} /><Waypoints {...shared} canGo={canGo} onGo={go} /></>}
          <Drive speed={speed} setSpeed={setSpeed} />
        </div>
      </div>
      <div className="grid">
        <Odometry />
        <Power />
        <Encoders />
        <Imu />
      </div>
    </div>
  )
}
