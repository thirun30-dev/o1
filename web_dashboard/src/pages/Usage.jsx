import { Support } from '../components/Info'
import { Card, Value, fmt } from '../components/ui'
import { PARTS } from '../robot'
import { usePoll } from '../ros/bridge'

const when = (t) => new Date(t * 1000).toLocaleString([], { dateStyle: 'short', timeStyle: 'short' })

export default function Usage() {
  const { data, error } = usePoll('/api/usage', 5000)
  const goals = data?.goals || []
  const done = goals.filter((g) => g.result === 'SUCCEEDED')
  const measured = done.filter((g) => g.pos_error_m !== undefined)
  const average = measured.length ? measured.reduce((s, g) => s + g.pos_error_m, 0) / measured.length : null

  return (
    <div className="page">
      <Card title="AMR usage" tag={data ? `since ${when(data.since)}` : 'no data'}>
        {error && <p className="warn">{error}</p>}
        <div className="values big">
          <Value label="Distance travelled" value={data ? fmt(data.distance_m, 1) : '—'} unit="m" />
          <Value label="Time in motion" value={data ? fmt(data.drive_s / 60, 1) : '—'} unit="min" />
          <Value label="Navigation goals" value={data ? String(goals.length) : '—'} />
          <Value label="Goals reached" value={goals.length ? fmt((done.length / goals.length) * 100, 0) : '—'} unit="%" />
          <Value label="Average arrival error" value={average === null ? '—' : fmt(average * 100, 1)} unit="cm" />
        </div>
      </Card>
      <div className="two">
        <Card title="Navigation history">
          <div className="scroll">
            <table>
              <thead><tr><th>Time</th><th>Target</th><th>Result</th><th>Error</th></tr></thead>
              <tbody>
                {[...goals].reverse().slice(0, 40).map((g) => (
                  <tr key={g.t}>
                    <td>{when(g.t)}</td>
                    <td>{g.name}</td>
                    <td><span className={'tag ' + (g.result === 'SUCCEEDED' ? 'ok' : g.result === 'FAILED' ? 'bad' : 'muted')}>{g.result}</span></td>
                    <td>{g.pos_error_m === undefined ? '—' : `${(g.pos_error_m * 100).toFixed(1)} cm, ${g.yaw_error_deg.toFixed(1)}°`}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
          {data && !goals.length && <p className="empty">No navigation goals recorded yet.</p>}
        </Card>
        <Card title="Activity log">
          <ul className="list scroll">
            {[...(data?.events || [])].reverse().slice(0, 40).map((e) => (
              <li key={e.t}><div><b>{e.type === 'mode' ? `Mode: ${e.text}` : e.text}</b><small>{when(e.t)}</small></div></li>
            ))}
          </ul>
          {data && !data.events.length && <p className="empty">Nothing recorded yet.</p>}
        </Card>
      </div>
      <div className="two">
        <Card title="Hardware used">
          <table><tbody>{PARTS.map((p) => <tr key={p.id}><th>{p.name}</th><td>{p.detail}</td></tr>)}</tbody></table>
        </Card>
        <Support />
      </div>
    </div>
  )
}
