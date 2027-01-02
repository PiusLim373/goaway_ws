import { test } from 'node:test'
import assert from 'node:assert/strict'
import { runStep } from '../src/lib/stepRunner.js'
import { SKILLS, planSteps } from '../server/skills.js'

const ALL = Object.keys(SKILLS)
const base = { fresh: true, policy: 'htx', mode: 'joint_lock', paused: true, routeOpen: false, missionOpen: false }
const stepOf = (skill, state = base) => planSteps([{ skill }], state, ALL).steps.at(-1)

// timeline: [[ms after the command, changes to the state], ...]
function robot(start, timeline, answer = { success: true, message: 'ok' }) {
  let t = 0
  let sentAt = null
  const sent = []
  const state = () => {
    const s = { ...start }
    if (sentAt !== null) for (const [ms, change] of timeline) if (t - sentAt >= ms) Object.assign(s, change)
    return s
  }
  return { sent, clock: () => t, io: { state, now: () => t, sleep: async (ms) => { t += ms }, send: async (cmd) => { sent.push(cmd); sentAt = t; return answer } } }
}

test('a flip is done once it ran and the robot stands again', async () => {
  const r = robot(base, [[200, { mode: 'front_flip' }], [2500, { mode: 'joint_lock' }]])
  const out = await runStep(stepOf('front_flip'), r.io)
  assert.equal(out.ok, true)
  assert.deepEqual(r.sent, ['front_flip'])
  assert.ok(r.clock() >= 3500)
})

test('a flip that never started is not done', async () => {
  const out = await runStep(stepOf('front_flip'), robot(base, []).io)
  assert.deepEqual([out.ok, /did not start/.test(out.message)], [false, true])
})

test('a flip that ends walking or in damping failed', async () => {
  const run = (end) => runStep(stepOf('front_flip'), robot(base, [[200, { mode: 'front_flip' }], [2500, { mode: end }]]).io)
  assert.match((await run('balance_stand')).message, /caught itself/)
  const down = await run('damping')
  assert.equal(down.ok, false)
  assert.match(down.message, /damping/)
})

test("the robot's own refusal is passed on", async () => {
  const out = await runStep(stepOf('front_flip'), robot(base, [], { success: false, message: "the robot isn't standing level and still" }).io)
  assert.deepEqual(out, { ok: false, message: "the robot isn't standing level and still" })
})

test('the mode changed since the card was shown: nothing is sent', async () => {
  const step = stepOf('front_flip')
  for (const change of [{ mode: 'damping' }, { policy: 'unitree' }, { paused: false }, { fresh: false }, { missionOpen: true }, { routeOpen: true }]) {
    const r = robot({ ...base, ...change }, [])
    assert.equal((await runStep(step, r.io)).ok, false)
    assert.deepEqual(r.sent, [])
  }
})

test('damping is sent from any mode', async () => {
  const r = robot({ ...base, mode: 'balance_stand', paused: false }, [[200, { mode: 'damping' }]])
  assert.equal((await runStep(stepOf('damp'), r.io)).ok, true)
  assert.deepEqual(r.sent, ['damp'])
})

test('status lost in the middle is a failure, a short gap is not', async () => {
  const lost = await runStep(stepOf('front_flip'), robot(base, [[200, { mode: 'front_flip' }], [1000, { fresh: false, mode: '' }]]).io)
  assert.match(lost.message, /lost the robot's status/i)
  const gap = await runStep(stepOf('front_flip'), robot(base, [[200, { mode: 'front_flip' }], [1000, { fresh: false }], [2000, { fresh: true, mode: 'joint_lock' }]]).io)
  assert.equal(gap.ok, true)
})

test('lying down in HTX passes lie_down on the way to damping', async () => {
  const r = robot(base, [[200, { mode: 'lie_down' }], [3000, { mode: 'damping' }]])
  assert.equal((await runStep(stepOf('lie_down'), r.io)).ok, true)
})

test('standing up needs to hold longer', async () => {
  const r = robot({ ...base, mode: 'damping' }, [[200, { mode: 'joint_lock' }]])
  assert.equal((await runStep(stepOf('stand', { ...base, mode: 'damping' }), r.io)).ok, true)
  assert.ok(r.clock() >= 3200)
})

test('a switch is done when the robot reports the new locomotion, or times out', async () => {
  const start = { ...base, policy: 'unitree', mode: 'damping' }
  assert.equal((await runStep(stepOf('use_htx', start), robot(start, [[4000, { policy: 'htx' }]]).io)).ok, true)
  const r = robot(start, [])
  assert.match((await runStep(stepOf('use_htx', start), r.io)).message, /did not finish/)
  assert.ok(r.clock() >= 30000)
})

test('rising on the rear legs, or falling on the way', async () => {
  const step = stepOf('upright_walk')
  assert.equal((await runStep(step, robot(base, [[200, { mode: 'upright_rising' }], [3000, { mode: 'upright_walk' }]]).io)).ok, true)
  const fell = robot(base, [[200, { mode: 'upright_rising' }], [3000, { mode: 'balance_stand' }]])
  assert.equal((await runStep(step, fell.io)).ok, false)
  assert.ok(fell.clock() < 10000)
})
