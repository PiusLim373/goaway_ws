// What the assistant's LLM can call. Nothing is done here: skills, pause and restart become a card,
// and the page runs it by the same calls as its buttons. There is no tool to drive or to send the
// robot on a trip: trips belong to the C2.
//   run(name, args) -> { content: what the LLM reads, card?, ask?, guide?, photos? and images?,
//                        pending?: wait for the user }
import { SKILLS, planSteps } from './skills.js'
import { stepsFor } from './guideSteps.js'

const CAMERA_TIMEOUT_MS = 4000   // the camera node starts on demand
const MAX_OPTIONS = 6

const fn = (name, description, properties = {}, required = []) =>
  ({ type: 'function', function: { name, description, parameters: { type: 'object', properties, required } } })

export function toolDefs(guides, allowed) {
  const list = guides.map((g) => `${g.id}: ${g.when}`).join('; ')
  return [
    fn('do_skills', "Have the robot do one or more skills, in order. Name only what the user asked for: missing steps, such as standing up or switching to HTX, are added by themselves. The user confirms every step on a card", {
      skills: {
        type: 'array',
        items: {
          type: 'object', required: ['skill'],
          properties: { skill: { type: 'string', enum: allowed }, times: { type: 'integer', description: 'How many times in a row, 1 by default' } },
        },
      },
    }, ['skills']),
    fn('look', 'Take a picture with the front camera now. The user sees it, and you can describe it'),
    fn('pause', 'Stop navigation and driving now. Not an emergency stop'),
    fn('unpause', 'Hand the robot to navigation, so the C2 can move it. The user confirms on a card first'),
    fn('restart_goaway', "Restart goaway_ws, the robot's whole ROS software (the goaway_run container). The user confirms on a card first"),
    fn('ask_user', 'Ask the user something, with options to click. They can also type their own answer', {
      question: { type: 'string' }, options: { type: 'array', items: { type: 'string' }, description: '2 to 5 short options' },
    }, ['question', 'options']),
    ...(guides.length ? [fn('start_guide', `Show the user on screen where to click, step by step. ${list}`, {
      guide: { type: 'string', enum: guides.map((g) => g.id) },
    }, ['guide'])] : []),
  ]
}

const MODE = {
  off: 'off', damping: 'damping (SIT), on the ground', lie_down: 'lying down (SIT)', joint_lock: 'standing (STAND LOCK)', balance_stand: 'walk mode (WALK)',
  upright_walk: 'upright on the rear legs',
}
// The robot's state as the LLM reads it, sent with every question
export function stateLine(s) {
  const why = (s?.cannot ?? []).join(' ')
  if (!s?.fresh) return `Robot: no live status. ${why || 'The status is not coming in.'}`
  return `Robot: ${[
    `mode ${MODE[s.mode] ?? (s.mode || 'unknown').replaceAll('_', ' ')}`,
    `locomotion ${s.policy === 'htx' ? 'HTX' : s.policy === 'unitree' ? 'Unitree' : 'unknown'}`,
    Number.isFinite(s.battery) ? `battery ${s.battery} %` : 'battery unknown',
    s.paused ? 'paused (the joystick and skills work)' : 'not paused (navigation owns it)',
    `navigation ${(s.navigation || 'unknown').replaceAll('_', ' ')}`,
    `localization ${(s.localization || 'unknown').replaceAll('_', ' ')}${s.mapLoaded ? '' : ', no map loaded'}`,
    `C2 ${s.c2 || 'unknown'}`,
    s.jointTemps && `hottest joint ${s.jointTemps.max} °C (${s.jointTemps.joint})`,
    s.odometry && `FAST_LIO ${s.odometry}`,
    s.routeOpen && 'a route is unfinished', s.missionOpen && 'a mission is unfinished',
    s.heightScanLost && 'height scan lost: keep off stairs',
  ].filter(Boolean).join('; ')}.${why ? ` Problems: ${why}` : ' No problems.'}`
}

export function createTools({ state, allowed, guides, cameraUrl, clock }) {
  const card = (c) => ({ card: c, pending: true, content: 'Shown to the user on a card, not decided yet.' })

  const tools = {
    async do_skills({ skills }) {
      const wants = (Array.isArray(skills) ? skills : []).map((w) => (typeof w === 'string' ? { skill: w } : w ?? {}))
        .map(({ skill, times }) => ({ skill: String(skill), ...(times !== undefined && times !== null && { times: Number(times) }) }))
      const plan = planSteps(wants, state, allowed)
      if (plan.refuse) return `Not possible: ${plan.refuse} Tell the user.`
      if (!plan.steps.length) return 'Nothing to do: the robot is already in that mode.'
      const shown = plan.steps.filter((s) => !s.auto)
      return card({ kind: 'steps', title: wants.map((w) => `${SKILLS[w.skill].title}${w.times > 1 ? ` x${w.times}` : ''}`).join(', '), total: shown.length, steps: plan.steps })
    },
    async look() {
      let res
      try {
        res = await fetch(`${cameraUrl}/front.jpg`, { signal: AbortSignal.timeout(CAMERA_TIMEOUT_MS) })
      } catch { return 'No picture: the camera node is not running. Tell the user, and describe nothing.' }
      if (!res.ok) {
        const { error } = await res.json().catch(() => ({}))
        return `No picture: ${error ?? `the camera answered ${res.status}`}. Tell the user, and describe nothing.`
      }
      const image = Buffer.from(await res.arrayBuffer()).toString('base64')
      return { content: `The front camera's picture, taken ${clock()}. The user sees it too.`, photos: [{ title: 'Front camera', sub: clock() }], images: [image] }
    },
    async pause() {
      if (state?.fresh && state.paused) return 'The robot is already paused.'
      return { ...card({ kind: 'pause', auto: true, title: 'Pause' }), content: 'Pausing now.' }
    },
    async unpause() {
      if (!state?.fresh) return "Not possible: the robot's status is not coming in."
      if (!state.paused) return 'The robot is not paused.'
      if (state.mode !== 'balance_stand') return 'Not possible: it can only be unpaused in walk mode. Offer to enter walk mode first (do_skills).'
      return card({ kind: 'unpause', title: 'Unpause', button: 'Unpause', note: 'Navigation takes over: the robot may start moving at once.' })
    },
    async restart_goaway() {
      if (state?.fresh && state.policy === 'htx' && !['off', 'damping'].includes(state.mode)) {
        return 'Not possible now: HTX is holding the robot up, and the restart is refused until it is in damping. Offer to lie down first (do_skills), then restart.'
      }
      return card({ kind: 'restart', title: 'Restart goaway_ws', button: 'Restart' })   // its text: src/services/reboot.js
    },
    async ask_user({ question, options }) {
      const list = (Array.isArray(options) ? options : []).filter((o) => typeof o === 'string' && o.trim()).slice(0, MAX_OPTIONS)
      if (typeof question !== 'string' || !question.trim()) return 'ask_user needs a question.'
      return { content: 'Not answered yet.', pending: true, ask: { question, options: list } }
    },
    async start_guide({ guide }) {
      const g = guides.find((x) => x.id === guide)
      if (!g) return `There is no guide "${guide}".`
      if (!stepsFor(g, state).length) return `Nothing to show: the robot is already past the steps of "${g.title}". Tell the user.`
      return { content: `The guide "${g.title}" is running on the user's screen.`, guide: g }
    },
  }

  return async function run(name, args) {
    if (!Object.hasOwn(tools, name)) return { content: `There is no tool "${name}".` }
    try {
      const out = await tools[name](args && typeof args === 'object' ? args : {})
      return typeof out === 'string' ? { content: out } : out
    } catch (err) {
      return { content: `That failed: ${err.message}` }
    }
  }
}
