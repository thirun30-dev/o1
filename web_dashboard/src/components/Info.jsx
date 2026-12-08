import { usePoll } from '../ros/bridge'
import { Card } from './ui'

export function Support() {
  const { data } = usePoll('/api/auth', 30000)
  const info = data?.manufacturer || {}
  const rows = [['Company', 'company'], ['Email', 'email'], ['Phone', 'phone'], ['Address', 'address']]
  const missing = data && rows.some(([, key]) => !info[key])
  return (
    <Card title="Manufacturer support" tag={missing ? 'to be updated' : undefined} tone="warning">
      <table><tbody>
        {rows.map(([label, key]) => <tr key={key}><th>{label}</th><td>{info[key] || '—'}</td></tr>)}
      </tbody></table>
      {missing && <p className="hint">Add the missing details in server/manufacturer.json on the AMR.</p>}
    </Card>
  )
}
