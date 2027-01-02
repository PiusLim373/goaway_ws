// What the assistant can have the robot do, and the steps that lead there. Used by the server
// (to plan) and by the page (to run). The LLM only names skills: the order of modes, the missing
// steps and the counting are decided here, by the same rules as the page's gears and
// goaway_quadruped_controller. cmd: see callService in src/services/rosbridge.js.

export const MAX_STEPS = 10

const GROUND = ['lie_down', 'damping']
const STANDING = ['joint_lock', 'balance_stand']
const ARMS = ['shake_hand_left', 'shake_hand_right', 'wave_left', 'wave_right']

// kind: mode and switch are ways to get somewhere (goal), trick and arm are done each time asked.
// duringRoute: also while a paused route or mission waits to go on
const mode = (cmd, title, modes, extra) => ({ cmd, title, kind: 'mode', goal: { modes }, ...extra })
const trick = (cmd, title) => ({ cmd, title, kind: 'trick' })
const arm = (cmd, title) => ({ cmd, title, kind: 'arm' })
export const SKILLS = {
  stand: mode('stand_up', 'Stand Up', ['joint_lock'], { duringRoute: true }),
  lie_down: mode('stand_down', 'Lie Down', GROUND),
  walk_mode: mode('balance_stand', 'Enter Walk Mode', ['balance_stand'], { duringRoute: true }),
  damp: { cmd: 'damp', title: 'Put in Damping', kind: 'damp', duringRoute: true },
  recovery: { cmd: 'recovery_stand', title: 'Recovery', kind: 'recovery', duringRoute: true },
  use_htx: { cmd: 'use_htx', title: 'Switch to HTX', kind: 'switch', goal: { policy: 'htx' } },
  use_unitree: { cmd: 'use_unitree', title: 'Switch to Unitree', kind: 'switch', goal: { policy: 'unitree' } },
  donkey_kick: trick('donkey_kick', 'Donkey Kick'),
  quick_buck: trick('quick_buck', 'Quick Buck'),
  front_flip: trick('front_flip', 'Front Flip'),
  back_flip: trick('back_flip', 'Back Flip'),
  side_flip_left: trick('side_flip_left', 'Side Flip Left'),
  side_flip_right: trick('side_flip_right', 'Side Flip Right'),
  upright_walk: mode('upright_walk', 'Upright Walk', ['upright_walk', ...ARMS], { policy: 'htx' }),
  come_down: mode('come_down', 'Come Down', ['joint_lock']),
  shake_hand_left: arm('shake_hand_left', 'Shake Hand Left'),
  shake_hand_right: arm('shake_hand_right', 'Shake Hand Right'),
  wave_left: arm('wave_left', 'Wave Left'),
  wave_right: arm('wave_right', 'Wave Right'),
  arm_back: { cmd: null, title: 'Put the Arm Back', kind: 'arm_back' },
}
const TITLE = Object.fromEntries(Object.values(SKILLS).filter((s) => s.cmd).map((s) => [s.cmd, s.title]))
const PERFORM = new Set(['donkey_kick', 'quick_buck', 'front_flip', 'back_flip', 'side_flip_left', 'side_flip_right', 'recovery_stand', 'upright_walk', ...ARMS])
// Steps in which the body stays where it is: no question about the area
const STILL = new Set(['balance_stand', 'use_htx', 'use_unitree', 'damp'])

// The way from one mode to the next. damp is only the way out of off: while standing, it lets the
// robot sink, so it is never a shortcut to the ground.
const WAYS = [
  ['htx', ['off'], 'damp', 'htx', ['damping']],
  ['htx', ['damping'], 'stand_up', 'htx', ['joint_lock']],
  ['htx', ['joint_lock'], 'balance_stand', 'htx', ['balance_stand']],
  ['htx', ['balance_stand'], 'stand_up', 'htx', ['joint_lock']],
  ['htx', ['joint_lock'], 'stand_down', 'htx', ['damping']],
  ['htx', ['damping'], 'use_unitree', 'unitree', GROUND],
  ['htx', ['joint_lock'], 'upright_walk', 'htx', ['upright_walk']],
  ['htx', ['upright_walk'], 'come_down', 'htx', ['joint_lock']],
  ...ARMS.map((a) => ['htx', [a], a, 'htx', ['upright_walk']]),
  ['unitree', GROUND, 'stand_up', 'unitree', ['joint_lock']],
  ['unitree', ['joint_lock'], 'balance_stand', 'unitree', ['balance_stand']],
  ['unitree', ['balance_stand'], 'stand_up', 'unitree', ['joint_lock']],
  ['unitree', ['joint_lock'], 'stand_down', 'unitree', GROUND],
  ['unitree', GROUND, 'use_htx', 'htx', ['damping']],
]
const KNOWN = { htx: new Set(WAYS.filter((w) => w[0] === 'htx').flatMap((w) => w[1])), unitree: new Set(WAYS.filter((w) => w[0] === 'unitree').flatMap((w) => w[1])) }

// Modes that end by themselves
export const BUSY = new Set([...Object.values(SKILLS).filter((s) => s.kind === 'trick').map((s) => s.cmd),
  'recovery_stand', 'upright_rising', 'upright_arm_back', 'upright_tipped', 'upright_coming_down', 'locomotion'])

const within = (modes, goal) => modes.every((m) => goal.includes(m))
const meets = (pos, goal) => (!goal.policy || pos.policy === goal.policy) && (!goal.modes || within(pos.modes, goal.modes))

function makeStep(cmd, from, to) {
  const back = ARMS.includes(cmd) && from.modes[0] === cmd
  const title = back ? SKILLS.arm_back.title : cmd === 'stand_up' && from.modes[0] === 'balance_stand' ? 'Enter Stand Lock' : TITLE[cmd]
  return {
    cmd, title, button: PERFORM.has(cmd) && !back ? `Perform ${title}` : title, from, to, clear: PERFORM.has(cmd) || (!STILL.has(cmd) && from.modes[0] !== 'balance_stand'),
    ...(cmd === 'damp' && { note: 'The motors only brake: a standing robot sinks to the ground.' }),
  }
}

// The fewest steps from pos to the goal, or null
function route(pos, goal) {
  const queue = [{ pos, steps: [] }]
  const seen = new Set()
  while (queue.length) {
    const { pos: p, steps } = queue.shift()
    if (meets(p, goal)) return steps
    const key = `${p.policy} ${p.modes}`
    if (seen.has(key)) continue
    seen.add(key)
    for (const [policy, from, cmd, toPolicy, toModes] of WAYS) {
      if (p.policy !== policy || !within(p.modes, from)) continue
      const to = { policy: toPolicy, modes: toModes }
      queue.push({ pos: to, steps: [...steps, makeStep(cmd, { policy, modes: cmd === 'use_htx' || from === GROUND ? from : p.modes }, to)] })
    }
  }
  return null
}

// A trick that fails is caught in walk mode: one that started there ends the same, good or not
export const landingUnknown = (step) => SKILLS[step?.cmd]?.kind === 'trick' && step.from?.modes[0] === 'balance_stand'

const refuse = (text) => ({ refuse: text })

// wants: [{ skill, times? }] in order. state: see src/lib/robotState.js. allowed: skill ids.
// -> { steps: [{ cmd, title, button, from, to, clear, auto?, note?, n?, of? }] } or { refuse: why }
export function planSteps(wants, state, allowed) {
  if (!Array.isArray(wants) || !wants.length) return refuse('No skill was named.')
  for (const { skill, times } of wants) {
    if (!Object.hasOwn(SKILLS, skill)) return refuse(`There is no skill called "${skill}".`)
    if (!allowed.includes(skill)) return refuse(`${SKILLS[skill].title} is not allowed on this robot (skills.json).`)
    if (times !== undefined && !(Number.isInteger(times) && times > 0)) return refuse(`How many times should it do ${SKILLS[skill].title}?`)
  }
  const repeats = (w) => (['trick', 'arm'].includes(SKILLS[w.skill].kind) ? w.times ?? 1 : 1)
  const tooMany = refuse(`That is more than ${MAX_STEPS} steps, the most in one go. Ask for fewer.`)
  if (wants.reduce((n, w) => n + repeats(w), 0) > MAX_STEPS) return tooMany

  if (!state?.fresh) return refuse("The robot's status is not coming in, so nothing can be started.")
  const onlyDamp = wants.every((w) => w.skill === 'damp')
  if (!onlyDamp) {
    if (!KNOWN[state.policy]) return refuse('It is not known yet which locomotion is active (HTX or Unitree).')
    if (BUSY.has(state.mode)) return refuse(`The robot is still busy (${state.mode.replaceAll('_', ' ')}). Wait until it has finished.`)
    if (!KNOWN[state.policy].has(state.mode)) return refuse(`The robot is in a mode the assistant can't start from (${state.mode || 'unknown'}).`)
    if (state.routeOpen || state.missionOpen) {
      const what = state.missionOpen ? 'mission' : 'route'
      if (!state.paused) return refuse(`The robot is on a ${what}. Pause it first.`)
      const bad = wants.find((w) => !SKILLS[w.skill].duringRoute)
      if (bad) return refuse(`${SKILLS[bad.skill].title} is not possible while a ${what} is unfinished.`)
    }
  }

  let pos = { policy: state.policy, modes: [state.mode] }
  const steps = []
  const go = (goal) => {
    const way = route(pos, goal)
    if (!way) return false
    steps.push(...way)
    if (way.length) pos = way.at(-1).to
    return true
  }
  const noWay = (s) => refuse(`There is no way from the robot's mode (${state.mode.replaceAll('_', ' ')}) to ${s.title}.`)

  for (const w of wants) {
    const s = SKILLS[w.skill]
    const of = repeats(w)
    if (s.goal) {
      if (!go({ ...s.goal, ...(s.policy && { policy: s.policy }) })) return noWay(s)
    } else if (s.kind === 'damp') {
      const to = { policy: pos.policy, modes: ['damping'] }
      if (!meets(pos, to)) { steps.push(makeStep('damp', pos, to)); pos = to }
    } else if (s.kind === 'recovery') {
      if (!go({ policy: 'htx' })) return noWay(s)
      if (!['damping', ...STANDING].includes(pos.modes[0]) && !go({ policy: 'htx', modes: ['damping'] })) return noWay(s)
      const to = { policy: 'htx', modes: ['damping'] }
      steps.push(makeStep(s.cmd, pos, to)); pos = to
    } else if (s.kind === 'arm_back') {
      if (!ARMS.includes(pos.modes[0])) return refuse('No arm is out.')
      if (!go({ policy: 'htx', modes: ['upright_walk'] })) return noWay(s)
    } else {
      for (let n = 1; n <= of; n++) {
        const count = of > 1 && { n, of }
        if (s.kind === 'arm') {
          if (pos.modes[0] === s.cmd && of === 1) continue   // already out
          if (!go({ policy: 'htx', modes: ['upright_walk'] })) return noWay(s)
          const to = { policy: 'htx', modes: [s.cmd] }
          steps.push({ ...makeStep(s.cmd, pos, to), ...count }); pos = to
        } else {
          if (!go({ policy: 'htx', modes: STANDING })) return noWay(s)
          steps.push({ ...makeStep(s.cmd, pos, pos), ...count, ...(landingUnknown(steps.at(-1)) && { note: 'First check that it landed well.' }) })
        }
      }
    }
  }
  if (steps.length > MAX_STEPS) return tooMany
  // Pausing only stops things; the robot takes no command while navigation owns it
  if (!state.paused && !onlyDamp && steps.length) {
    steps.unshift({ cmd: 'pause', title: 'Pause', button: 'Pause', auto: true, clear: false, from: null, to: null })
  }
  return { steps }
}
