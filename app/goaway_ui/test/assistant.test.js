import { test } from 'node:test'
import assert from 'node:assert/strict'
import { apply, closeDraft, dropPending, finishStep, fit, recall, remember, resized, settle, stepAt, stepsSaid, toWire, waiting, withId } from '../src/lib/assistant.js'
import { FOOTER_H, chatArea } from '../src/lib/layout.js'

const S = (title, extra) => ({ cmd: title.toLowerCase(), title, button: `Perform ${title}`, ...extra })
const card = () => withId({ role: 'tool', content: 'Shown', pending: true, card: { kind: 'steps', title: 'x', steps: [S('Stand Up'), S('Back Flip', { n: 1, of: 2 }), S('Back Flip', { n: 2, of: 2 })] } })
const OK = { ok: true, message: 'Done' }

test('steps go one by one, and the LLM hears once at the end', () => {
  let m = card()
  assert.equal(stepAt(m).title, 'Stand Up')
  m = finishStep(m, OK)
  assert.equal(m.pending, true)
  assert.equal(stepAt(m).n, 1)
  m = finishStep(finishStep(m, OK), OK)
  assert.equal(m.pending, false)
  assert.equal(stepAt(m), undefined)
  assert.equal(m.result.ok, true)
  assert.match(m.content, /^Done, as the robot reported: Stand Up, Back Flip \(1 of 2\), Back Flip \(2 of 2\)\.$/)
})

test('a failed step ends the list', () => {
  const m = finishStep(finishStep(card(), OK), { ok: false, message: 'The robot is now in walk mode' })
  assert.equal(m.pending, false)
  assert.equal(m.result.ok, false)
  assert.equal(stepAt(m), undefined)
  assert.match(m.content, /reported: Stand Up\. Failed: Back Flip \(1 of 2\): The robot is now in walk mode\. Not started: Back Flip \(2 of 2\)\./)
})

test('Cancel drops the steps left', () => {
  const m = finishStep(card(), OK)
  assert.match(stepsSaid(m, 'cancelled'), /reported: Stand Up\. The user cancelled the rest: Back Flip \(1 of 2\), Back Flip \(2 of 2\)\./)
  assert.match(stepsSaid(card(), 'cancelled'), /^Nothing was done\. The user cancelled/)
})

test('a new message drops the open steps, a running one still gets its result', () => {
  const [open] = dropPending([finishStep(card(), OK)])
  assert.equal(open.pending, false)
  assert.match(open.content, /wrote a message instead.*Not started|Not started.*wrote a message/s)
  const [running] = dropPending([{ ...finishStep(card(), OK), sending: true }])
  assert.match(running.content, /Still running, result not known yet: Back Flip \(1 of 2\)/)
  const over = finishStep(running, OK)
  assert.equal(over.pending, false)
  assert.equal(over.sending, false)
  assert.match(over.content, /reported: Stand Up, Back Flip \(1 of 2\)\..*Not started: Back Flip \(2 of 2\)/s)
  assert.equal(stepAt(over), undefined)
})

test('other cards and questions', () => {
  const ask = withId({ role: 'tool', content: '', pending: true, ask: { question: 'q', options: [] } })
  assert.equal(waiting([ask]), true)
  assert.equal(waiting(settle([ask], ask.id, 'x', OK)), false)
  assert.equal(dropPending([ask])[0].result.skipped, true)
})

test('the page-only parts are not sent, and old pictures are left out', () => {
  const out = toWire([withId({ role: 'user', content: 'a' }), ...Array.from({ length: 4 }, () => withId({ role: 'tool', content: 'p', images: ['QQ=='], photos: [] })), { ...withId({ role: 'assistant', content: 'half' }), draft: true }])
  assert.equal(out.length, 5)
  assert.deepEqual(Object.keys(out[0]), ['role', 'content'])
  assert.equal(out.filter((m) => m.images).length, 3)
})

test('a reply is written as a draft, then kept', () => {
  let l = apply([], { type: 'thinking', text: 'h' }, 10, 0)
  l = apply(l, { type: 'text', text: 'Hi' }, 20)
  assert.equal(l[0].draft, true)
  assert.equal(closeDraft(l)[0].content, 'Hi')
  l = apply(l, { type: 'message', message: { role: 'assistant', content: 'Hi.' } }, 30)
  assert.deepEqual([l.length, l[0].draft, l[0].content, l[0].thinking], [1, undefined, 'Hi.', 'h'])
})

test('the arrow keys go through the sent messages', () => {
  const [a, b, pic] = [{ text: 'a', images: [] }, { text: 'b', images: [] }, { text: 'b', images: ['QQ=='] }]
  const sent = remember(remember(remember([], a), b), { ...b })
  assert.deepEqual(sent, [a, b])
  assert.deepEqual(remember(sent, pic), [a, b, pic])
  const up = recall(sent, null, -1, 'draft')
  assert.equal(up.show, b)
  assert.deepEqual(recall(sent, up.now, 1, ''), { now: null, show: 'draft' })
})

test('the panel never reaches the footer, where the ESTOP is', () => {
  const view = chatArea({ width: 1200, height: 800 })
  assert.equal(view.height, 800 - FOOTER_H)
  for (const b of [fit({ x: 50, y: 5000, w: 440, h: 640 }, view), fit({ x: 0, y: 0, w: 9999, h: 9999 }, view), resized({ x: 0, y: 100, w: 440, h: 500 }, 's', 0, 5000, view)]) {
    assert.ok(b.y >= 0 && b.y + b.h <= view.height, JSON.stringify(b))
  }
  const low = chatArea({ width: 800, height: 300 })
  const tiny = fit({ x: 0, y: 200, w: 440, h: 640 }, low)
  assert.ok(tiny.y + tiny.h <= low.height)
})

test('after a trick in walk mode the LLM hears that the landing is not known', () => {
  const walk = { policy: 'htx', modes: ['balance_stand'] }
  const said = (from) => stepsSaid({ card: { steps: [{ cmd: 'back_flip', title: 'Back Flip', from, to: from }] }, results: [{ ok: true, message: 'Done' }] })
  assert.match(said(walk), /caught fall/)
  assert.doesNotMatch(said({ policy: 'htx', modes: ['joint_lock'] }), /caught fall/)
})
