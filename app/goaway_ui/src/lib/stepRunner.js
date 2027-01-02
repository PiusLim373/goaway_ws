// Runs one step of a plan (server/skills.js) and judges it by what the robot reports, never by
// the command having been accepted.
import { BUSY, SKILLS } from '../../server/skills.js'

const POLL_MS = 200
const HOLD_MS = 1000           // a mode counts once it held this long
const STAND_HOLD_MS = 3000     // joint_lock is reported while the robot is still rising
const LOST_MS = 3000
const START_MS = 3000          // a trick shows its own mode within this
const LIMIT_MS = 20000
const SWITCH_LIMIT_MS = 30000

const TRICKS = new Set(Object.values(SKILLS).filter((s) => s.kind === 'trick').map((s) => s.cmd))
const DURING_ROUTE = new Set(Object.values(SKILLS).filter((s) => s.duringRoute).map((s) => s.cmd))
const words = (mode) => (mode || 'unknown').replaceAll('_', ' ')
const isAt = (s, place) => s.policy === place.policy && place.modes.includes(s.mode)
// HTX's lie_down ends in damping by itself
const passing = (s) => BUSY.has(s.mode) || (s.policy === 'htx' && s.mode === 'lie_down')
const no = (message) => ({ ok: false, message })

// Why this step can't start now, or null: the robot may have changed since the plan was made
export function stepBlocked(step, s) {
  if (!s.fresh) return "The robot's status is not coming in"
  if (step.auto || step.cmd === 'damp') return null
  if (!s.paused) return 'The robot is not paused any more, navigation owns it'
  if ((s.routeOpen || s.missionOpen) && !DURING_ROUTE.has(step.cmd)) return 'A route or mission is unfinished'
  if (!isAt(s, step.from)) return `The robot is now in another mode (${words(s.mode)}, ${s.policy || 'no locomotion'})`
  return null
}

// send(cmd) -> { success, message }, state() -> the live snapshot. -> { ok, message }
export async function runStep(step, { send, state, now = Date.now, sleep = (ms) => new Promise((r) => setTimeout(r, ms)) }) {
  const why = stepBlocked(step, state())
  if (why) return no(why)
  let answer
  try { answer = await send(step.cmd) } catch (err) { return no(err?.message ?? String(err)) }
  if (!answer.success) return no(answer.message || 'The robot refused')
  const begun = now()
  if (step.auto) {
    while (!state().paused) {
      if (now() - begun > LIMIT_MS) return no('The robot did not report that it paused')
      await sleep(POLL_MS)
    }
    return { ok: true, message: 'Paused' }
  }

  const trick = TRICKS.has(step.cmd)
  const hold = step.cmd === 'stand_up' ? STAND_HOLD_MS : HOLD_MS
  const limit = step.cmd === 'use_htx' || step.cmd === 'use_unitree' ? SWITCH_LIMIT_MS : LIMIT_MS
  let ran = false       // it left where it started
  let since = null      // when the present mode began
  let key = ''
  let seenAt = begun
  for (;;) {
    await sleep(POLL_MS)
    const s = state()
    const t = now()
    if (s.fresh) {
      seenAt = t
      if (key !== `${s.policy} ${s.mode}`) { key = `${s.policy} ${s.mode}`; since = t }
      if (trick ? s.mode === step.cmd : step.from && !isAt(s, step.from)) ran = true
      const held = t - since >= hold
      if (isAt(s, step.to) && held && (ran || !trick)) return { ok: true, message: 'Done' }
      if (trick && !ran && t - begun > START_MS) return no('The robot accepted it but it did not start')
      if (ran && held && !passing(s) && !isAt(s, step.to)) {
        return no(s.mode === 'balance_stand' ? 'It did not work out: the robot caught itself and is standing in walk mode'
          : `It did not work out: the robot ended in ${words(s.mode)}`)
      }
    } else if (t - seenAt > LOST_MS) return no("Lost the robot's status, so the result is not known")
    if (t - begun > limit) return no(`It did not finish in time, the robot is in ${words(s.mode)} (${s.policy || 'no locomotion'})`)
  }
}
