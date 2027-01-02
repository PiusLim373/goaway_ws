import { test } from 'node:test'
import assert from 'node:assert/strict'
import { readdirSync, readFileSync } from 'node:fs'
import { follow, placeTip, startAt } from '../src/lib/guide.js'
import { stepsFor } from '../server/guideSteps.js'
import { chatArea } from '../src/lib/layout.js'

const { guides } = JSON.parse(readFileSync(new URL('../../goaway_llm/guides.json', import.meta.url), 'utf8'))
const src = new URL('../src/', import.meta.url)
const lines = readdirSync(src, { recursive: true }).filter((f) => f.endsWith('.jsx')).flatMap((f) => readFileSync(new URL(f, src), 'utf8').split('\n'))
const marked = (at) => lines.some((l) => /guide|arrowBtn\(/i.test(l) && (l.includes(`'${at}'`) || l.includes(`"${at}"`)))
const st = (mode, policy = 'htx', paused = true) => ({ fresh: true, mode, policy, paused })
const ats = (id, state) => stepsFor(guides.find((g) => g.id === id), state).map((s) => s.at)

test('every step points at something that exists', () => {
  assert.deepEqual(guides.map((g) => g.id).sort(), ['do_trick', 'htx_not_driving', 'make_map', 'pause_unpause', 'recover', 'restart_software', 'stand_up', 'switch_locomotion', 'walk'])
  for (const g of guides) {
    assert.ok(g.title && g.when && g.steps.length, g.id)
    for (const s of g.steps) { assert.ok(s.text, g.id); assert.ok(marked(s.at), `${g.id}: no data-guide "${s.at}"`) }
  }
})

test('steps the robot is already past are left out', () => {
  assert.deepEqual(ats('stand_up', st('damping')), ['nav.dashboard', 'gear.right', 'modal.confirm'])
  assert.deepEqual(ats('stand_up', st('off')), ['nav.dashboard', 'estop', 'gear.right', 'modal.confirm'])
  assert.deepEqual(ats('stand_up', st('joint_lock')), [])
  assert.deepEqual(ats('walk', st('balance_stand')), ['nav.dashboard', 'speed', 'joystick', 'safety'])
  assert.equal(ats('walk', st('balance_stand', 'htx', false))[1], 'robot.pause')
  assert.deepEqual(ats('switch_locomotion', st('balance_stand', 'unitree')), ['nav.dashboard', 'gear.left', 'modal.confirm', 'gear.left', 'modal.confirm', 'loco.switch', 'modal.confirm'])
  assert.deepEqual(ats('switch_locomotion', st('lie_down', 'unitree')), ['nav.dashboard', 'loco.switch', 'modal.confirm'])
  assert.deepEqual(ats('htx_not_driving', st('damping')), [])
  const pause = (...a) => stepsFor(guides.find((g) => g.id === 'pause_unpause'), st(...a))
  for (const [state, words] of [[['balance_stand', 'htx', false], /Click PAUSE/], [['balance_stand'], /click UNPAUSE/], [['joint_lock'], /only in WALK/], [['damping'], /only in WALK/], [['upright_walk'], /only in WALK/]]) {
    const steps = pause(...state)
    assert.deepEqual(steps.map((s) => s.at), ['footer.pause'], state.join()); assert.match(steps[0].text, words)
  }
  assert.deepEqual(ats('do_trick', st('wave_left'))[1], 'gear.upright')
})

test('without a status every step is shown that is not for one state only', () => {
  assert.ok(!ats('stand_up', { fresh: false }).includes('estop'))
  assert.ok(ats('stand_up', undefined).includes('gear.right'))
})

test('a cancelled question leads back, not on', () => {
  const steps = ['estop', 'gear.right', 'modal.confirm', 'gear.right', 'modal.confirm'].map((at) => ({ at }))
  const seen = (at) => at !== 'modal.confirm'
  assert.equal(follow(steps, 2, seen, false), 2)
  assert.equal(follow(steps, 2, seen, true), 1)
})

test('the page steps are skipped when the page is open', () => {
  const steps = [{ at: 'nav', nav: true }, { at: 'a' }]
  assert.equal(startAt(steps, () => true), 1)
  assert.equal(startAt(steps, (at) => at === 'nav'), 0)
})

test('the tip stays above the footer', () => {
  const view = chatArea({ width: 1400, height: 800 })
  const tip = { width: 280, height: 130 }
  for (const rect of [{ left: 560, top: 750, width: 280, height: 40 }, { left: 20, top: 750, width: 90, height: 40 }]) {
    assert.ok(placeTip(rect, tip, view).top + tip.height <= view.height)
  }
})

test('a guide never clicks', () => {
  assert.doesNotMatch(readFileSync(new URL('components/assistant/GuideOverlay.jsx', src), 'utf8'), /\.click\(|dispatchEvent/)
})

test('a question is never skipped, also while its dialog is still opening', () => {
  const steps = ['gear.left', 'modal.confirm', 'loco.switch'].map((at) => ({ at }))
  const seen = (at) => at !== 'modal.confirm'
  assert.equal(follow(steps, 1, seen, false), 1)
  assert.equal(follow(steps, 1, seen, true), 0)
  assert.equal(follow([{ at: 'robot.pause' }, { at: 'gear.left' }], 0, (at) => at === 'gear.left', false), 1)
})
