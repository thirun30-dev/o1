import { useEffect, useRef, useState } from 'react'
import { api, bridge } from '../ros/bridge'

const GREETING = { role: 'assistant', content: 'Ask me about Optimus: wiring, sensors, faults, how to use the app, or who to contact for hardware support.' }

const ChatIcon = () => (
  <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.8" strokeLinejoin="round" aria-hidden="true">
    <path d="M4 5h16v11H9l-5 4z" />
  </svg>
)

export default function ChatBot() {
  const [open, setOpen] = useState(false)
  const [messages, setMessages] = useState([GREETING])
  const [text, setText] = useState('')
  const [busy, setBusy] = useState(false)
  const end = useRef(null)

  useEffect(() => { end.current?.scrollIntoView({ block: 'nearest' }) }, [messages, open, busy])

  const ask = async (question) => {
    if (!question.trim() || busy) return
    const history = [...messages, { role: 'user', content: question.trim() }]
    setMessages(history)
    setText('')
    if (!bridge.session) {
      setMessages([...history, { role: 'assistant', content: 'Connect to the robot first. The assistant runs on the Raspberry Pi.' }])
      return
    }
    setBusy(true)
    try {
      const res = await api('/api/chat', { method: 'POST', timeout: 90000, body: JSON.stringify({ messages: history.slice(1).map(({ role, content }) => ({ role, content })) }) })
      setMessages([...history, { role: 'assistant', content: res.reply, offline: res.source === 'offline' }])
    } catch (err) {
      setMessages([...history, { role: 'assistant', content: `Could not reach the assistant: ${err.message}` }])
    }
    setBusy(false)
  }

  return (
    <>
      {open && (
        <div className="chat" role="dialog" aria-label="Optimus assistant">
          <header><b><ChatIcon />Optimus assistant</b><button onClick={() => setOpen(false)} aria-label="Close">×</button></header>
          <div className="log" aria-live="polite">
            {messages.map((m, i) => (
              <p key={i} className={m.role}>{m.content}{m.offline && <small>Offline answer (AI not available)</small>}</p>
            ))}
            {busy && <p className="assistant typing"><span /><span /><span /></p>}
            <div ref={end} />
          </div>
          {messages.length === 1 && (
            <div className="chips">
              {['Manufacturer contact details', 'LiDAR is not publishing', 'How do I wire the IMU?'].map((q) => <button key={q} onClick={() => ask(q)}>{q}</button>)}
            </div>
          )}
          <form onSubmit={(e) => { e.preventDefault(); ask(text) }}>
            <input value={text} onChange={(e) => setText(e.target.value)} placeholder="Type your question" maxLength={2000} aria-label="Question" />
            <button disabled={busy || !text.trim()}>Send</button>
          </form>
        </div>
      )}
      <button className={'chat-button' + (open ? ' open' : '')} onClick={() => setOpen(!open)} aria-label={open ? 'Close assistant' : 'Open assistant'}>
        {open ? <span>×</span> : <ChatIcon />}
      </button>
    </>
  )
}
