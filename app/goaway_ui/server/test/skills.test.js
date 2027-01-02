import { test } from 'node:test'
import assert from 'node:assert/strict'
import { MAX_STEPS, SKILLS, planSteps } from '../skills.js'

const ALL = Object.keys(SKILLS)
const at = (policy, mode, extra = {}) => ({ fresh: true, policy, mode, paused: true, routeOpen: false, missionOpen: false, ...extra })
const plan = (state, ...wants) => planSteps(wants.map((w) => (typeof w === 'string' ? { skill: w } : w)), state, ALL)
const cmds = (out) => { assert.ok(out.steps, out.refuse); return out.steps.map((s) => s.cmd) }

test('flips from Unitree standing: to the ground, to HTX, up again, then each flip counted', () => {
  const out = plan(at('unitree', 'joint_lock'), { skill: 'back_flip', times: 2 }, 'front_flip')
  assert.deepEqual(cmds(out), ['stand_down', 'use_htx', 'stand_up', 'back_flip', 'back_flip', 'front_flip'])
  const flips = out.steps.slice(3)
  assert.deepEqual(flips.map((s) => [s.n, s.of]), [[1, 2], [2, 2], [undefined, undefined]])
  assert.ok(flips.every((s) => s.clear))
  assert.equal(flips[0].button, 'Perform Back Flip')
  assert.equal(out.steps[1].button, 'Switch to HTX')
  assert.deepEqual(out.steps[1].from, { policy: 'unitree', modes: ['lie_down', 'damping'] })
})

test('switching always goes by the ground, never through damping while standing', () => {
  assert.deepEqual(cmds(plan(at('unitree', 'balance_stand'), 'use_htx')), ['stand_up', 'stand_down', 'use_htx'])
  assert.deepEqual(cmds(plan(at('htx', 'balance_stand'), 'use_unitree')), ['stand_up', 'stand_down', 'use_unitree'])
  assert.deepEqual(cmds(plan(at('unitree', 'damping'), 'use_htx')), ['use_htx'])
  assert.deepEqual(cmds(plan(at('htx', 'upright_walk'), 'use_unitree')), ['come_down', 'stand_down', 'use_unitree'])
})

test('HTX off is damped first', () => {
  assert.deepEqual(cmds(plan(at('htx', 'off'), 'stand')), ['damp', 'stand_up'])
  assert.deepEqual(cmds(plan(at('htx', 'off'), 'damp')), ['damp'])
})

test('tricks start from walk mode as well, and the next one asks about the landing', () => {
  const one = plan(at('htx', 'balance_stand'), 'front_flip')
  assert.deepEqual(cmds(one), ['front_flip'])
  assert.deepEqual(one.steps[0].to, { policy: 'htx', modes: ['balance_stand'] })
  const two = plan(at('htx', 'balance_stand'), 'donkey_kick', 'quick_buck')
  assert.deepEqual(cmds(two), ['donkey_kick', 'quick_buck'])
  assert.equal(two.steps[0].note, undefined)
  assert.match(two.steps[1].note, /landed well/)
  assert.ok(plan(at('htx', 'joint_lock'), 'donkey_kick', 'quick_buck').steps.every((s) => !s.note))
})

test('an arm goes back before the other comes out', () => {
  const out = plan(at('htx', 'joint_lock'), 'shake_hand_left', 'wave_right')
  assert.deepEqual(cmds(out), ['upright_walk', 'shake_hand_left', 'shake_hand_left', 'wave_right'])
  assert.equal(out.steps[1].title, 'Shake Hand Left')
  assert.equal(out.steps[2].title, 'Put the Arm Back')
  assert.deepEqual(cmds(plan(at('htx', 'wave_left'), 'arm_back')), ['wave_left'])
  assert.deepEqual(cmds(plan(at('htx', 'wave_left'), 'wave_left')), [])
  assert.match(plan(at('htx', 'upright_walk'), 'arm_back').refuse, /no arm is out/i)
})

test('recovery ends lying down, so the next skill stands up', () => {
  assert.deepEqual(cmds(plan(at('htx', 'damping'), 'recovery', 'front_flip')), ['recovery_stand', 'stand_up', 'front_flip'])
})

test('already there: nothing to do', () => {
  assert.deepEqual(cmds(plan(at('htx', 'joint_lock'), 'stand')), [])
  assert.deepEqual(cmds(plan(at('htx', 'damping'), 'use_htx')), [])
})

test('an unpaused robot with no route is paused first, by itself', () => {
  const out = plan(at('htx', 'balance_stand', { paused: false }), 'front_flip')
  assert.deepEqual(cmds(out), ['pause', 'front_flip'])
  assert.equal(out.steps[0].auto, true)
  assert.ok(!out.steps[1].auto)
  assert.deepEqual(cmds(plan(at('htx', 'balance_stand', { paused: false }), 'damp')), ['damp'])
})

test('refusals say why', () => {
  const s = at('htx', 'joint_lock')
  assert.match(plan({ ...s, fresh: false }, 'stand').refuse, /status/)
  assert.match(planSteps([{ skill: 'front_flip' }], s, ['stand']).refuse, /Front Flip.*not allowed/)
  assert.match(plan(s, 'moonwalk').refuse, /moonwalk/)
  assert.match(plan(s).refuse, /skill/)
  assert.match(plan(at('htx', 'back_flip'), 'stand').refuse, /still/)
  assert.match(plan(at('htx', 'upright_rising'), 'come_down').refuse, /still/)
  assert.match(plan(at('', 'joint_lock'), 'stand').refuse, /locomotion/)
  assert.match(plan(at('unitree', 'pose'), 'stand').refuse, /pose/)
})

test('a route or mission blocks everything but standing, walk mode, recovery and damping', () => {
  for (const open of ['routeOpen', 'missionOpen']) {
    const s = at('htx', 'joint_lock', { [open]: true })
    for (const skill of ['front_flip', 'lie_down', 'use_unitree', 'upright_walk']) assert.match(plan(s, skill).refuse, /route|mission/)
    assert.deepEqual(cmds(plan(s, 'walk_mode')), ['balance_stand'])
    assert.match(plan({ ...s, paused: false }, 'walk_mode').refuse, /pause/i)
    assert.deepEqual(cmds(plan({ ...s, paused: false }, 'damp')), ['damp'])
  }
})

test('too many steps are refused with the limit, never cut', () => {
  const s = at('htx', 'joint_lock')
  assert.match(plan(s, { skill: 'back_flip', times: 50 }).refuse, new RegExp(String(MAX_STEPS)))
  assert.match(plan(at('unitree', 'joint_lock'), { skill: 'back_flip', times: 8 }).refuse, new RegExp(String(MAX_STEPS)))
  assert.equal(cmds(plan(s, { skill: 'back_flip', times: 10 })).length, 10)
  for (const times of [0, -1, 1.5, 'two', NaN]) assert.match(plan(s, { skill: 'back_flip', times }).refuse, /how many/i)
})
