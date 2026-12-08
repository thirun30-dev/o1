import { useCallback, useEffect, useState } from 'react'
import ChatBot from './components/ChatBot'
import { Toast, useAction } from './components/ui'
import Connect from './pages/Connect'
import Dashboard from './pages/Dashboard'
import Landing from './pages/Landing'
import Robot from './pages/Robot'
import Testing from './pages/Testing'
import Usage from './pages/Usage'
import { bridge, useStatus, useTopic } from './ros/bridge'
import { connect, saved } from './ros/link'

const NAV = [
  ['dashboard', 'Operate', '◎'],
  ['robot', 'Robot', '▣'],
  ['testing', 'Testing', '⚙'],
  ['usage', 'Usage', '≡']
]

function EStop() {
  const state = useTopic('state')
  const button = useTopic('estopButton', 0)
  const act = useAction()
  const stopped = state?.is_emergency_stop
  return (
    <div className="estop">
      {button?.data && <span className="tag bad">STOP BUTTON PRESSED</span>}
      {stopped && <button onClick={() => window.confirm('Reset the emergency stop? Make sure the robot is safe.') && act(bridge.call('/amr/reset_emergency_stop', 'std_srvs/srv/Trigger'))}>Reset</button>}
      <button className={'stop' + (stopped ? ' latched' : '')} onClick={() => {
        bridge.velocity(0, 0)
        act(bridge.call('/amr/emergency_stop', 'std_srvs/srv/Trigger', {}, 5000))
      }}>{stopped ? 'STOPPED' : 'E-STOP'}</button>
    </div>
  )
}

function Shell() {
  const [view, setView] = useState('home')
  const [ready, setReady] = useState(false)
  const [speed, setSpeed] = useState('slow')
  const status = useStatus()

  useEffect(() => { connect(saved()) }, [])

  const go = (id) => { setView(id); window.scrollTo(0, 0) }
  const connected = Boolean(bridge.session)

  return (
    <>
      <header className="topbar">
        <button className="brand" onClick={() => go('home')}><img src="/icon.svg" alt="" /> OPTIMUS</button>
        <nav>
          {NAV.map(([id, label, icon]) => (
            <button key={id} className={view === id ? 'on' : ''} disabled={!ready} onClick={() => go(id)}>
              <i aria-hidden="true">{icon}</i>{label}
            </button>
          ))}
        </nav>
        <button className="link" onClick={() => go('connect')}>
          <span className={'dot ' + (status === 'online' ? 'ok pulse' : connected ? 'warning pulse' : 'muted')} />
          {status === 'online' ? 'Connected' : connected ? 'Reconnecting' : 'Not connected'}
        </button>
        {connected && <EStop />}
      </header>
      {ready && status !== 'online' && <p className="banner">Connection to the robot lost. It stops by itself when commands stop arriving. Reconnecting…</p>}
      <main key={view}>
        {view === 'home' && <Landing startLabel={ready ? 'Open dashboard' : 'Connect'} onStart={() => go(ready ? 'dashboard' : 'connect')} />}
        {view === 'connect' && <Connect onReady={() => { setReady(true); go('dashboard') }} />}
        {view === 'dashboard' && <Dashboard speed={speed} setSpeed={setSpeed} />}
        {view === 'robot' && <Robot />}
        {view === 'testing' && <Testing />}
        {view === 'usage' && <Usage />}
      </main>
      <ChatBot />
    </>
  )
}

export default function App() {
  const [toasts, setToasts] = useState([])
  const toast = useCallback((text, tone = 'ok') => {
    const id = Math.random()
    setToasts((t) => [...t.slice(-2), { id, text, tone }])
    setTimeout(() => setToasts((t) => t.filter((x) => x.id !== id)), 5000)
  }, [])
  return (
    <Toast.Provider value={toast}>
      <Shell />
      <div className="toasts" role="status">{toasts.map((t) => <p key={t.id} className={t.tone}>{t.text}</p>)}</div>
    </Toast.Provider>
  )
}
