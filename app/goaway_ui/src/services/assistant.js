// The assistant's server (/api/assistant), and the robot commands behind its cards.
import { callService, setQuadrupedPaused } from './rosbridge'
import { restartTarget } from './reboot'

export const assistantHealth = () => fetch('/api/assistant/health').then((r) => r.json())

// Calls onEvent for each line of the answer; rejects when it can't be reached or breaks off
export async function streamChat(body, onEvent, signal) {
  const res = await fetch('/api/assistant/chat', { method: 'POST', signal, headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) })
  if (!res.ok) throw new Error(res.status === 413 ? 'The conversation is too large. Start a new chat.' : (await res.json().catch(() => null))?.error ?? `HTTP ${res.status}`)
  const reader = res.body.pipeThrough(new TextDecoderStream()).getReader()
  let buf = ''
  let ended = false
  for (;;) {
    const { value, done } = await reader.read()
    if (done) break
    const lines = (buf + value).split('\n')
    buf = lines.pop()
    for (const l of lines) {
      if (!l) continue
      const e = JSON.parse(l)
      ended ||= e.type === 'done' || e.type === 'error'
      onEvent(e)
    }
  }
  if (!ended) throw new Error('The answer broke off.')
}

const ANSWER_MS = 15000
// A service of goaway_quadruped_controller as a promise of { success, message }. A lost connection
// never answers, so there is a time limit.
const call = (start) => new Promise((resolve, reject) => {
  const t = setTimeout(() => reject(new Error('The robot did not answer, so it is not known whether it took the command')), ANSWER_MS)
  start((r) => { clearTimeout(t); resolve(r) }, (err) => { clearTimeout(t); reject(new Error(String(err?.message ?? err))) })
})

// The command of one step: what the page's own buttons send
export const sendCommand = (cmd) => call((ok, bad) => (cmd === 'pause' ? setQuadrupedPaused(true, ok, bad) : callService(cmd, ok, bad)))

const POLL_MS = 200
async function until(done, ms) {
  for (const end = Date.now() + ms; Date.now() < end;) {
    if (done()) return true
    await new Promise((r) => setTimeout(r, POLL_MS))
  }
  return done()
}

const PAUSE_MS = 6000
const BACK_MS = 180000
async function setPaused(paused, state) {
  const r = await call((ok, bad) => setQuadrupedPaused(paused, ok, bad))
  if (!r.success) return { ok: false, message: r.message || 'The robot refused' }
  const seen = await until(() => state().fresh && state().paused === paused, PAUSE_MS)
  const word = paused ? 'paused' : 'unpaused'
  return seen ? { ok: true, message: `The robot is ${word}` } : { ok: false, message: `The robot did not report that it is ${word}` }
}

const RUN = {
  pause: (state) => setPaused(true, state),
  unpause: (state) => {
    const s = state()
    // Checked again: the card may be old
    if (!s.fresh || s.mode !== 'balance_stand') return { ok: false, message: 'The robot is not in walk mode any more' }
    return setPaused(false, state)
  },
  restart: async (state) => {
    const r = await restartTarget('goaway_ws')
    if (!r.ok) return r
    const back = await until(() => state().fresh && state().policy, BACK_MS)
    return back ? { ok: true, message: 'goaway_ws restarted, the robot reports again' } : { ok: false, message: 'goaway_ws restarted, but the robot does not report its status yet' }
  },
}

// A card that is not a list of steps. state(): the live snapshot. -> { ok, message }
export async function runCard(card, state) {
  try { return await RUN[card.kind](state) } catch (err) { return { ok: false, message: err.message } }
}
