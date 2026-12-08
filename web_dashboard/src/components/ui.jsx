import { createContext, useContext } from 'react'

export const Toast = createContext(() => {})
export const useToast = () => useContext(Toast)

export const fmt = (v, digits = 2) => (v === null || v === undefined || Number.isNaN(v) ? '—' : Number(v).toFixed(digits))
export const deg = (rad) => (rad === null || rad === undefined ? null : (rad * 180) / Math.PI)

export function Card({ title, tag, tone, children, className = '' }) {
  return (
    <section className={'card ' + className}>
      {title && (
        <header>
          <h3>{title}</h3>
          {tag && <span className={'tag ' + (tone || '')}>{tag}</span>}
        </header>
      )}
      {children}
    </section>
  )
}

export function Value({ label, value, unit }) {
  return (
    <div className="value">
      <span>{label}</span>
      <b>{value}{value !== '—' && unit ? <i> {unit}</i> : null}</b>
    </div>
  )
}

/** Runs a ROS service call and reports the outcome. */
export function useAction() {
  const toast = useToast()
  return async (promise, okText) => {
    try {
      const res = await promise
      const ok = res?.success !== false
      toast(res?.message || okText || 'Done', ok ? 'ok' : 'bad')
      return ok
    } catch (err) {
      toast(err.message, 'bad')
      return false
    }
  }
}
