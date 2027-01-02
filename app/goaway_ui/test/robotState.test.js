import { test } from 'node:test'
import assert from 'node:assert/strict'
import { snapshot } from '../src/lib/robotState.js'

const status = (extra = {}) => ({
  battery_percentage: 71, robot_mode: 'joint_lock', locomotion_policy: 'htx', is_paused: true, navigation_state: 'paused',
  localization_status: 'localized', c2_status: 'connected', current_map_id: 'm1', current_navplan_id: 0, current_navplan_status: '',
  height_scan_lost: false, walking_enabled: false, ...extra,
})
const snap = (extra, more = {}) => snapshot({ status: status(extra), statusActive: true, ...more })

test('the facts the planner needs', () => {
  const s = snap()
  assert.deepEqual([s.fresh, s.policy, s.mode, s.paused, s.routeOpen, s.missionOpen], [true, 'htx', 'joint_lock', true, false, false])
  assert.equal(s.battery, 71)
})

test('no status: nothing is claimed', () => {
  for (const s of [snapshot({ status: null, statusActive: false }), snapshot({ status: status(), statusActive: false })]) {
    assert.equal(s.fresh, false)
    assert.equal(s.mode, '')
    assert.equal(s.battery, null)
    assert.match(s.cannot[0], /status/)
  }
})

test('an unfinished route or mission', () => {
  for (const st of ['accepted', 'executing']) assert.equal(snap({ current_navplan_status: st }).routeOpen, true)
  for (const st of ['completed', 'canceled', '']) assert.equal(snap({ current_navplan_status: st }).routeOpen, false)
  for (const [state, open] of [['running', true], ['paused', true], ['completed', false], ['failed', false]]) {
    assert.equal(snap({}, { mission: JSON.stringify({ state }) }).missionOpen, open)
  }
  assert.equal(snap({}, { mission: 'not json' }).missionOpen, false)
})

test('HTX off is explained with its fix', () => {
  assert.match(snap({ robot_mode: 'off' }).cannot.join(' '), /ESTOP.*damp/)
  assert.deepEqual(snap().cannot, [])
  assert.match(snap({ is_paused: false }).cannot.join(' '), /navigation/)
})

test('the hottest joint', () => {
  const motor_state = Array.from({ length: 20 }, (_, i) => ({ temperature: i < 12 ? 30 + i : 99 }))
  assert.deepEqual(snap({}, { lowState: { motor_state } }).jointTemps, { max: 41, joint: 'RL Calf' })
  assert.equal(snap().jointTemps, null)
})

test('the zeros of a simulator without battery and temperatures are unknown, not real', () => {
  const s = snapshot({ status: { robot_mode: 'joint_lock', battery_percentage: 0 }, statusActive: true, lowState: { motor_state: Array.from({ length: 20 }, () => ({ temperature: 0 })) } })
  assert.equal(s.battery, null)
  assert.equal(s.jointTemps, null)
})
