import { after, before, beforeEach, test } from 'node:test'
import assert from 'node:assert/strict'
import { mkdtempSync, readFileSync, writeFileSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import express from 'express'
import { assistantRouter, badMessages, createMask, readInstructions, toHistory } from '../assistant.js'
import { stateLine, toolDefs } from '../assistantTools.js'
import { SKILLS } from '../skills.js'
import { fakeServer, listen } from './helpers.js'

const REAL = new URL('../../../goaway_llm/', import.meta.url).pathname
const STATE = {
  fresh: true, policy: 'htx', mode: 'joint_lock', paused: true, routeOpen: false, missionOpen: false, battery: 71, navigation: 'paused',
  localization: 'localized', mapLoaded: true, c2: 'connected', heightScanLost: false, odometry: 'ready', jointTemps: { max: 41, joint: 'RL Calf' }, cannot: [],
}
let dir, llm, camera, srv, asked, script, picture
const user = (content) => ({ role: 'user', content })
const call = (name, args = {}) => [{ content: '', tool_calls: [{ function: { name, arguments: args } }] }]

before(async () => {
  dir = mkdtempSync(join(tmpdir(), 'goaway_llm_'))
  writeFileSync(join(dir, 'system_prompt.txt'), 'You are the test helper.')
  writeFileSync(join(dir, 'rules.md'), 'Be brief.')
  writeFileSync(join(dir, 'knowledge.md'), '')
  writeFileSync(join(dir, 'guides.json'), JSON.stringify({ guides: [{ id: 'g1', title: 'One', when: 'to test', steps: [{ at: 'estop', text: 'Click' }] }] }))
  writeFileSync(join(dir, 'skills.json'), JSON.stringify({ sim: Object.keys(SKILLS), robot: ['stand', 'damp'] }))
  llm = await fakeServer((app) => {
    app.get('/api/ps', (_q, r) => r.json({ models: [{ name: 'm' }] }))
    app.post('/api/chat', (q, r) => {
      asked.push(q.body)
      for (const m of script.shift()) r.write(`${JSON.stringify({ message: m })}\n`)
      r.end(`${JSON.stringify({ done: true, prompt_eval_count: 10, eval_count: 3 })}\n`)
    })
  })
  camera = await fakeServer((app) => app.get('/front.jpg', (_q, r) => (picture ? r.type('image/jpeg').send(picture) : r.status(503).json({ error: 'no frames from front' }))))
  srv = await start('sim')
})
const start = (profile, url = llm.url, cam = camera.url) => {
  const app = express()
  app.use('/api/assistant', assistantRouter({ dir, profile, cameraUrl: cam, llm: { url, model: 'm', think: 'low', context: 32768 } }))
  return listen(app)
}
after(async () => { await srv.close(); await llm.close(); await camera.close() })
beforeEach(() => { asked = []; script = []; picture = Buffer.from('JPEG') })

async function chat(messages, state = STATE, base = srv.url) {
  const res = await fetch(`${base}/api/assistant/chat`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ messages, state }) })
  const text = await res.text()
  return res.ok ? text.trim().split('\n').map((l) => JSON.parse(l)) : { status: res.status, text }
}
const toolMessage = (events) => events.find((e) => e.type === 'message' && e.message.role === 'tool')?.message
const useTool = async (name, args, state) => { script = [call(name, args), [{ content: 'ok' }]]; return toolMessage(await chat([user('go')], state)) }

test('an answer streams, and the LLM gets the instructions and the live state', async () => {
  script = [[{ thinking: 'hm' }, { content: 'Hel' }, { content: 'lo.' }]]
  const events = await chat([user('hi')])
  assert.deepEqual(events.map((e) => e.type), ['thinking', 'text', 'text', 'message', 'done'])
  const [{ messages }] = asked
  assert.equal(messages[0].content, 'You are the test helper.\n\nBe brief.')
  assert.match(messages[1].content, /^hi\n\n\(From the robot.*STAND LOCK.*71 ?%/s)
})

test('the state in words', () => {
  assert.match(stateLine({ ...STATE, fresh: false, cannot: ['The status is not coming in.'] }), /not coming in/)
  assert.doesNotMatch(stateLine({ ...STATE, fresh: false, cannot: [] }), /71/)
  assert.match(stateLine({ ...STATE, mode: 'off', cannot: ['HTX is not driving the motors.'] }), /HTX is not driving/)
  assert.match(stateLine(undefined), /not coming in/)
})

test('skills become a card with the steps, or a refusal the LLM reads', async () => {
  const m = await useTool('do_skills', { skills: [{ skill: 'back_flip', times: 2 }] })
  assert.equal(m.pending, true)
  assert.equal(m.card.kind, 'steps')
  assert.deepEqual(m.card.steps.map((s) => s.cmd), ['back_flip', 'back_flip'])
  const no = await useTool('do_skills', { skills: [{ skill: 'back_flip', times: 50 }] })
  assert.equal(no.card, undefined)
  assert.match(no.content, /10 steps/)
  assert.match((await useTool('do_skills', { skills: [{ skill: 'stand' }] })).content, /already/i)
  assert.match((await useTool('do_skills', { skills: 'flip' })).content, /No skill/)
  assert.equal(asked.length, 7)   // a card waits for the user, the others go on
})

test('pause goes at once, unpause asks and needs walk mode', async () => {
  const p = await useTool('pause', {}, { ...STATE, paused: false })
  assert.deepEqual([p.card.kind, p.card.auto], ['pause', true])
  assert.match((await useTool('pause')).content, /already paused/)
  assert.match((await useTool('unpause')).content, /walk mode/i)
  const u = await useTool('unpause', {}, { ...STATE, mode: 'balance_stand' })
  assert.deepEqual([u.card.kind, u.card.auto], ['unpause', undefined])
})

test('restart is refused while HTX holds the robot up, and possible without a status', async () => {
  assert.match((await useTool('restart_goaway')).content, /lie down/i)
  for (const s of [{ ...STATE, mode: 'damping' }, { ...STATE, mode: 'off' }, { ...STATE, policy: 'unitree' }, { ...STATE, fresh: false, policy: '', mode: '' }]) {
    assert.equal((await useTool('restart_goaway', {}, s)).card.kind, 'restart')
  }
})

test('look sends the picture to the user and the LLM, or says there is none', async () => {
  const m = await useTool('look')
  assert.deepEqual(m.images, [picture.toString('base64')])
  assert.equal(m.photos.length, 1)
  assert.deepEqual(asked[1].messages.at(-1).images, m.images)
  picture = null
  const none = await useTool('look')
  assert.equal(none.images, undefined)
  assert.match(none.content, /No picture.*no frames/)
})

test('only allowed skills are offered', async () => {
  const robot = await start('robot')
  script = [call('do_skills', { skills: [{ skill: 'front_flip' }] }), [{ content: 'ok' }]]
  const m = toolMessage(await chat([user('flip')], STATE, robot.url))
  await robot.close()
  assert.match(m.content, /not allowed/)
  assert.deepEqual(asked[0].tools.find((t) => t.function.name === 'do_skills').function.parameters.properties.skills.items.properties.skill.enum, ['stand', 'damp'])
})

test('no tool drives the robot or sends it on a trip', () => {
  const names = toolDefs([{ id: 'g', when: 'x' }], Object.keys(SKILLS)).map((t) => t.function.name)
  assert.deepEqual(names, ['do_skills', 'look', 'pause', 'unpause', 'restart_goaway', 'ask_user', 'start_guide'])
})

test('a question and a guide reach the page', async () => {
  const q = await useTool('ask_user', { question: 'Which flip?', options: ['Front', 'Back'] })
  assert.deepEqual([q.pending, q.ask.options], [true, ['Front', 'Back']])
  assert.equal((await useTool('start_guide', { guide: 'g1' })).guide.title, 'One')
})

test('LLM offline, and a bad question', async () => {
  const off = await start('sim', 'http://127.0.0.1:9')
  const events = await chat([user('hi')], STATE, off.url)
  await off.close()
  assert.deepEqual([events.at(-1).type, events.at(-1).offline], ['error', true])
  assert.equal((await chat([])).status, 400)
  assert.equal(badMessages([{ role: 'system', content: 'x' }]), 'bad message')
})

test("the model's name is hidden, also when split", () => {
  const m = createMask()
  assert.equal(m.push('I am Qw') + m.push('en, by Ali') + m.push('baba') + m.flush(), 'I am Goaway Assistant, by Goaway Assistant')
})

test("a pasted picture reaches the LLM with the question", async () => {
  script = [[{ content: 'ok' }]]
  await chat([{ ...user('what is this button?'), images: ['QQ=='] }])
  const last = asked[0].messages.at(-1)
  assert.deepEqual(last.images, ['QQ=='])
  assert.match(last.content, /^what is this button/)
})

test('a thinking tag that slips into the answer is hidden, with what came before it', async () => {
  script = [[{ content: 'It stands.' }, { content: '\n</thi' }, { content: 'nk>\n\nIt stands now.' }]]
  const out = await chat([user('is it standing?')])
  assert.ok(!JSON.stringify(out).includes('think>'))
  assert.equal(out.find((e) => e.type === 'message').message.content, 'It stands now.')
})

test('a long conversation loses its oldest questions and pictures', () => {
  const long = [user('a'.repeat(3000)), { role: 'assistant', content: 'x' }, user('last')]
  assert.deepEqual(toHistory(long, 500).map((m) => m.content), ['last'])
  const pics = Array.from({ length: 5 }, () => ({ role: 'tool', content: 'p', images: ['QQ=='] }))
  assert.equal(toHistory([user('q'), ...pics], 1e6).filter((m) => m.images).length, 3)
})

test('the real instruction files', async () => {
  const { system, guides, allowed } = await readInstructions(REAL, 'sim')
  assert.match(system, /Goaway Assistant/)
  assert.ok(Array.isArray(guides))
  assert.deepEqual([...allowed].sort(), Object.keys(SKILLS).sort())
  const robot = (await readInstructions(REAL, 'robot')).allowed
  assert.ok(robot.length && robot.every((s) => !['trick', 'arm'].includes(SKILLS[s].kind) && s !== 'upright_walk'))
  const knowledge = readFileSync(join(REAL, 'knowledge.md'), 'utf8')
  for (const s of Object.values(SKILLS)) if (s.kind === 'trick') assert.match(knowledge, new RegExp(s.title, 'i'))
  assert.deepEqual((await readInstructions(REAL, 'typo')).allowed, robot)
})
