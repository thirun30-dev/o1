// Finds the AMR and connects by itself once this device and the AMR share a network.
import { useSyncExternalStore } from 'react'
import { api, bridge, normalizeBase } from './bridge'

const isNative = Boolean(window.Capacitor?.isNativePlatform?.())

export const saved = () => ({
  // served by the Pi, the page's own address is the robot
  address: localStorage.getItem('optimus.address') || (isNative || !window.location.port ? '' : window.location.host),
  token: localStorage.getItem('optimus.token') || ''
})

let state = { step: 'idle' }
let run = 0
const listeners = new Set()
const set = (next) => { state = next; listeners.forEach((l) => l()) }
const sleep = (ms) => new Promise((r) => setTimeout(r, ms))
const unreachable = (err) => err.name === 'TypeError' || err.name === 'AbortError' || err.name === 'SyntaxError'

/** step: need-address | searching | different | need-code | linked */
export async function connect({ address, token }) {
  const mine = ++run
  bridge.disconnect()
  let base = ''
  try { base = normalizeBase(address) } catch { /* reported below */ }
  if (!base) return set({ step: 'need-address', error: address ? 'That address is not valid' : '' })
  set({ step: 'searching', base })
  while (mine === run) {
    try {
      const start = performance.now()
      const { network } = await api('/api/ping', { timeout: 4000 }, { base })
      if (mine !== run) return
      const found = { base, network, latency: Math.round(performance.now() - start) }
      if (!network?.same) set({ step: 'different', ...found })
      else if (!token) return set({ step: 'need-code', ...found })
      else {
        try {
          await api('/api/auth', {}, { base, token })
        } catch (err) {
          if (unreachable(err)) throw err
          // stop here: retrying a wrong code would lock this device out
          return set({ step: 'need-code', ...found, error: err.message })
        }
        if (mine !== run) return
        localStorage.setItem('optimus.address', address)
        localStorage.setItem('optimus.token', token)
        bridge.connect(base, token)
        return set({ step: 'linked', ...found })
      }
    } catch {
      if (mine !== run) return
      set({ step: 'searching', base, error: navigator.onLine ? '' : 'This device is not on any network' })
    }
    await sleep(3000)
  }
}

const subscribe = (l) => { listeners.add(l); return () => listeners.delete(l) }
export const useLink = () => useSyncExternalStore(subscribe, () => state)
