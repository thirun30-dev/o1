import { useState } from 'react'
import { Card } from '../components/ui'
import { useStatus, useTopic } from '../ros/bridge'
import { connect, saved, useLink } from '../ros/link'

const isNative = Boolean(window.Capacitor?.isNativePlatform?.())

function Node({ icon, name, detail, on }) {
  return (
    <div className={'node' + (on ? ' on' : '')}>
      <span aria-hidden="true">{icon}</span>
      <b>{name}</b>
      <small>{detail}</small>
    </div>
  )
}

function Check({ ok, bad, label }) {
  return <li><span className={'dot ' + (ok ? 'ok' : bad ? 'bad' : 'muted')} />{label}</li>
}

export default function Connect({ onReady }) {
  const link = useLink()
  const status = useStatus()
  const state = useTopic('state')
  const health = useTopic('health', 3000)
  const [form, setForm] = useState(saved)
  const [editing, setEditing] = useState(false)

  const online = status === 'online'
  const found = Boolean(link.network)
  const linked = link.step === 'linked' && online
  const ready = online && Boolean(state)
  const critical = health ? ['lidar', 'odometry', 'tf'].filter((k) => health.components[k]?.status === 'ERROR') : []
  const askAddress = editing || link.step === 'need-address' || (isNative && link.step === 'searching')
  const askCode = editing || link.step === 'need-code' || link.step === 'need-address'

  const headline = {
    idle: 'Starting…',
    'need-address': 'Enter the AMR address',
    searching: 'Looking for the AMR…',
    different: 'Not on the same network',
    'need-code': 'Same network. Enter the access code',
    linked: online ? 'Connected' : 'Reconnecting…'
  }[link.step]

  const submit = (e) => {
    e.preventDefault()
    setEditing(false)
    connect(form)
  }

  return (
    <div className="connect">
      <Card>
        <h2 aria-live="polite">{headline}</h2>
        <div className={'link-map ' + (linked ? 'linked' : link.step === 'different' ? 'broken' : 'waiting')}>
          <Node icon="📱" name="This device" detail={link.network?.client || '—'} on={navigator.onLine} />
          <div className="wire"><i /></div>
          <Node icon="🤖" name="Optimus AMR" detail={link.network?.robot || '—'} on={found} />
        </div>
        <p className="hint center">
          {link.error ? <span className="warn-text">{link.error}</span>
            : link.step === 'different' ? 'Join the Wi-Fi that the AMR is on. It connects by itself.'
              : found ? `Same network${link.network.ssid ? `: ${link.network.ssid}` : ''} · ${link.latency} ms`
                : 'Put this device and the AMR on the same Wi-Fi. It connects by itself.'}
        </p>

        {(askAddress || askCode) && (
          <form onSubmit={submit}>
            {askAddress && (
              <label>AMR address
                <input value={form.address} onChange={(e) => setForm({ ...form, address: e.target.value })} placeholder="192.168.1.20:8080" autoCapitalize="none" autoCorrect="off" />
              </label>
            )}
            {askCode && (
              <label>Access code
                <input value={form.token} onChange={(e) => setForm({ ...form, token: e.target.value.toUpperCase() })} placeholder="Shown on the AMR" autoCapitalize="characters" autoCorrect="off" />
              </label>
            )}
            <button className="primary">Connect</button>
          </form>
        )}

        {link.step === 'linked' && (
          <ul className="checks">
            <Check ok={online} label="ROS bridge" />
            <Check ok={Boolean(state)} label="Robot software" />
            <Check ok={health && !critical.length} bad={critical.length > 0} label={critical.length ? `Fault: ${critical.join(', ')}` : 'Sensors'} />
          </ul>
        )}
        <button className="primary big-button" disabled={!ready} onClick={onReady}>{ready && critical.length ? 'Enter with faults' : 'Ready'}</button>

        {!askCode && !askAddress && <button className="quiet" onClick={() => { setForm(saved()); setEditing(true) }}>Change address or code</button>}

        <details>
          <summary>Not connecting?</summary>
          <ul className="plain">
            <li>Start the robot: <code>ros2 launch optimus_bot bringup.launch.py</code></li>
            <li>Start the app server: <code>scripts/start_app.sh</code>. It prints the address and code.</li>
            <li>Use the same <code>ROS_DOMAIN_ID</code> for both.</li>
            {isNative && <li>Allow this app the Nearby devices permission.</li>}
          </ul>
        </details>
      </Card>
    </div>
  )
}
