// The robot's assistant: a chat with an LLM (Ollama) that knows the robot's state and proposes skills.
// Copied from htxgrrt_c2 (src/c2_ui/server/assistant.js) and cut down; the two are kept apart.
// The browser keeps the conversation and sends all of it each time; nothing is stored here.
//
//   GET  /api/assistant/health   { ok, loaded }
//   POST /api/assistant/chat     { messages, state: src/lib/robotState.js } -> one JSON object per line:
//     { type: 'thinking' | 'text', text }   as it is written
//     { type: 'tool', name }                a tool is running
//     { type: 'message', message }          a finished message, to keep and send back next time
//     { type: 'done', usage } or { type: 'error', offline?, message }
//
// Its instructions are the files of GOAWAY_LLM_DIR (app/goaway_llm), read again for every message.
import express from 'express'
import { readFile } from 'node:fs/promises'
import path from 'node:path'
import { createTools, stateLine, toolDefs } from './assistantTools.js'

const PROMPT_FILES = ['system_prompt.txt', 'rules.md', 'knowledge.md']
const GUIDES_FILE = 'guides.json'
const SKILLS_FILE = 'skills.json'
const SAFE_PROFILE = 'robot'
const MAX_ROUNDS = 6
const REPLY_TIMEOUT_MS = 180_000
const HEALTH_TIMEOUT_MS = 3000
const WARM_EVERY_MS = 20_000
const MAX_IMAGES = 3   // the newest, of all in the conversation
// Without this the LLM makes up what was in a picture it no longer has
const GONE = '\n(The pictures of this message are no longer attached. To say anything about them, look again or ask for the screenshot again.)'
const IMAGE_TOKENS = 1500
const HISTORY_SHARE = 0.6   // of the context, the rest is for instructions, tool answers and the reply

// profile: which list of skills.json is allowed. An unknown one falls back to the real robot's.
export async function readInstructions(dir, profile) {
  const parts = await Promise.all(PROMPT_FILES.map((f) => readFile(path.join(dir, f), 'utf8').catch((err) => {
    console.error(`[ui_backend] assistant: ${f} not read: ${err.message}`)
    return ''
  })))
  let guides = []
  try {
    guides = JSON.parse(await readFile(path.join(dir, GUIDES_FILE), 'utf8')).guides
      .filter((g) => g.id && g.title && g.when && Array.isArray(g.steps) && g.steps.length && g.steps.every((s) => s.at && s.text))
  } catch (err) {
    console.error(`[ui_backend] assistant: ${GUIDES_FILE} not read: ${err.message}`)
  }
  let allowed = []
  try {
    const lists = JSON.parse(await readFile(path.join(dir, SKILLS_FILE), 'utf8'))
    allowed = lists[profile] ?? lists[SAFE_PROFILE] ?? []
  } catch (err) {
    console.error(`[ui_backend] assistant: ${SKILLS_FILE} not read: ${err.message}`)
  }
  return { allowed, system: parts.map((p) => p.trim()).filter(Boolean).join('\n\n'), guides }
}

// The model's own name must not reach the user, in the thinking either. Text comes in pieces, so
// the end of one that could be the start of a name waits for the next.
const NAMES = ['qwen', 'alibaba', 'tongyi', 'ollama', '通义', '千问', '阿里巴巴']
const NAMES_RE = new RegExp(NAMES.join('|'), 'gi')
// Sometimes the model writes its answer, this tag, and the answer again: only the last one counts
const THINK_END = '</think>'
const CUT = '\0'
const HIDDEN = [...NAMES, THINK_END]
export function createMask() {
  let held = ''
  return {
    push(text) {
      const all = (held + text).replace(NAMES_RE, 'Goaway Assistant').replaceAll(THINK_END, CUT)
      const low = all.toLowerCase()
      let keep = 0
      for (const n of HIDDEN) for (let k = Math.min(n.length - 1, low.length); k > keep; k--) if (low.endsWith(n.slice(0, k))) { keep = k; break }
      held = all.slice(all.length - keep)
      return all.slice(0, all.length - keep)
    },
    flush() { const out = held; held = ''; return out },
  }
}

const size = (m) => Buffer.byteLength(m.content) / 3 + (m.images?.length ?? 0) * IMAGE_TOKENS + JSON.stringify(m.tool_calls ?? '').length / 3

// Only what the LLM needs from the browser's messages, the oldest questions dropped when long
export function toHistory(messages, maxTokens) {
  const clean = messages.map((m) => ({
    role: m.role, content: m.content,
    ...(m.role !== 'assistant' && m.images?.length && { images: m.images }),
    ...(m.role === 'assistant' && m.tool_calls?.length && { tool_calls: m.tool_calls.map((c) => ({ function: { name: c.function.name, arguments: c.function.arguments } })) }),
    ...(m.role === 'tool' && { tool_name: m.tool_name }),
  }))
  let images = 0
  for (const m of clean.toReversed()) if (m.images) { images += m.images.length; if (images > MAX_IMAGES) { delete m.images; m.content += GONE } }
  let start = 0
  let total = clean.reduce((n, m) => n + size(m), 0)
  while (total > maxTokens) {
    const next = clean.findIndex((m, i) => i > start && m.role === 'user')
    if (next === -1) break
    for (let i = start; i < next; i++) total -= size(clean[i])
    start = next
  }
  return clean.slice(start)
}

const isImage = (s) => typeof s === 'string' && s.length > 0 && /^[A-Za-z0-9+/=]+$/.test(s)
export function badMessages(messages) {
  if (!Array.isArray(messages) || !messages.length || messages.length > 1000) return 'messages must be a list'
  for (const m of messages) {
    if (!m || !['user', 'assistant', 'tool'].includes(m.role) || typeof m.content !== 'string') return 'bad message'
    if (m.images !== undefined && !(Array.isArray(m.images) && m.images.every(isImage))) return 'bad image'
    if (m.tool_calls !== undefined && !(Array.isArray(m.tool_calls) && m.tool_calls.every((c) => typeof c?.function?.name === 'string'))) return 'bad tool call'
  }
  return messages.some((m) => m.role === 'user') ? null : 'no question'
}

async function* lines(stream) {
  const decoder = new TextDecoder()
  let buf = ''
  for await (const chunk of stream) {
    const parts = (buf + decoder.decode(chunk, { stream: true })).split('\n')
    buf = parts.pop()
    for (const l of parts) if (l.trim()) yield JSON.parse(l)
  }
  if (buf.trim()) yield JSON.parse(buf)
}

class Offline extends Error {}

const loadedNow = async (llm) => {
  const r = await fetch(`${llm.url}/api/ps`, { signal: AbortSignal.timeout(HEALTH_TIMEOUT_MS) })
  const { models = [] } = await r.json()
  return { ok: r.ok, loaded: models.some((m) => m.name === llm.model) }
}
const thinkOf = (llm) => (llm.think === 'off' ? false : llm.think)

// The model reads its instructions slowly but only once, so it does that before the first question:
// when it was just loaded, and after the instructions changed. Returns warm(), to call now and then.
export function createWarmer({ dir, profile, llm, busy }) {
  let read = null   // the instructions the loaded model has read
  let going = false
  return async function warm() {
    if (going || busy()) return false
    going = true
    try {
      if (!(await loadedNow(llm)).loaded) { read = null; return false }
      const { system, guides, allowed } = await readInstructions(dir, profile)
      const body = JSON.stringify({ model: llm.model, messages: [{ role: 'system', content: system }, { role: 'user', content: 'hi' }], tools: toolDefs(guides, allowed), think: thinkOf(llm), stream: false, options: { num_predict: 1 } })
      if (body === read || busy()) return false
      const r = await fetch(`${llm.url}/api/chat`, { method: 'POST', signal: AbortSignal.timeout(REPLY_TIMEOUT_MS), headers: { 'Content-Type': 'application/json' }, body })
      await r.arrayBuffer()
      if (r.ok) read = body
      return r.ok
    } catch {
      read = null
      return false
    } finally {
      going = false
    }
  }
}

export function assistantRouter({ dir, profile, cameraUrl, llm, timeZone, warm = false }) {
  const router = express.Router()
  let chats = 0
  if (warm) {
    const tick = createWarmer({ dir, profile, llm, busy: () => chats > 0 })
    tick()
    setInterval(tick, WARM_EVERY_MS).unref()
  }
  const clock = (options) => new Date().toLocaleString('en-GB', { timeZone, ...options })

  router.get('/health', async (_req, res) => {
    try {
      res.json(await loadedNow(llm))
    } catch {
      res.json({ ok: false, loaded: false })
    }
  })

  // One reply of the LLM, passed on as it is written: { content, tool_calls, usage }
  async function reply(messages, tools, signal, emit) {
    let res
    try {
      res = await fetch(`${llm.url}/api/chat`, {
        method: 'POST', signal, headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ model: llm.model, messages, stream: true, think: thinkOf(llm), ...(tools && { tools }) }),
      })
    } catch (err) {
      if (signal.aborted) throw err
      throw new Offline(err.message)
    }
    if (!res.ok) {
      const body = await res.json().catch(() => null)
      throw new Error(body?.error ?? `HTTP ${res.status}`)
    }
    const masks = { thinking: createMask(), text: createMask() }
    let content = ''
    const calls = []
    let end = null
    const put = (type, text) => {
      if (type === 'text') content = (content + text).split(CUT).at(-1)
      const shown = text.replaceAll(CUT, '')
      if (shown) emit({ type, text: shown })
    }
    for await (const d of lines(res.body)) {
      if (d.error) throw new Error(d.error)
      if (d.message?.thinking) put('thinking', masks.thinking.push(d.message.thinking))
      if (d.message?.content) put('text', masks.text.push(d.message.content))
      if (d.message?.tool_calls) calls.push(...d.message.tool_calls)
      if (d.done) end = d
    }
    if (!end) throw new Offline('the reply stopped halfway')
    put('thinking', masks.thinking.flush())
    put('text', masks.text.flush())
    return { content: content.trimStart(), calls, usage: { prompt: end.prompt_eval_count ?? 0, cached: end.prompt_eval_cached_count ?? 0, written: end.eval_count ?? 0 } }
  }

  const factsLine = (state) => `(From the robot's page, not typed by the user. Time: ${clock({ weekday: 'long', day: 'numeric', month: 'long', year: 'numeric', hour: '2-digit', minute: '2-digit' })}. Now: ${stateLine(state)})`

  router.post('/chat', express.json({ limit: '25mb' }), async (req, res) => {
    const { messages, state } = req.body ?? {}
    const bad = badMessages(messages)
    if (bad) return res.status(400).json({ error: bad })
    const gone = new AbortController()
    res.on('close', () => gone.abort())
    res.writeHead(200, { 'Content-Type': 'application/x-ndjson; charset=utf-8', 'Cache-Control': 'no-store' })
    chats += 1
    const emit = (e) => { if (!res.writableEnded && !res.destroyed) res.write(`${JSON.stringify(e)}\n`) }
    try {
      const { system, guides, allowed } = await readInstructions(dir, profile)
      const run = createTools({ state, allowed, guides, cameraUrl, clock: () => clock({ hour: '2-digit', minute: '2-digit', second: '2-digit' }) })
      const tools = toolDefs(guides, allowed)
      const line = factsLine(state)
      const history = toHistory(messages, llm.context * HISTORY_SHARE)
      const asked = history.findLastIndex((m) => m.role === 'user')
      history[asked] = { ...history[asked], content: `${history[asked].content}\n\n${line}` }
      for (let round = 1; round <= MAX_ROUNDS; round++) {
        const signal = AbortSignal.any([gone.signal, AbortSignal.timeout(REPLY_TIMEOUT_MS)])
        const r = await reply([{ role: 'system', content: system }, ...history], round < MAX_ROUNDS ? tools : null, signal, emit)
        const calls = r.calls.map((c) => ({ function: { name: c.function.name, arguments: c.function.arguments ?? {} } }))
        const said = { role: 'assistant', content: r.content || (calls.length ? '' : 'Sorry, I have no answer to that. Please ask it another way.'), ...(calls.length && { tool_calls: calls }) }
        history.push(said)
        emit({ type: 'message', message: said })
        let stop = !calls.length
        for (const { function: f } of calls) {
          emit({ type: 'tool', name: f.name })
          const { content, images, ...extra } = await run(f.name, f.arguments)
          const message = { role: 'tool', tool_name: f.name, content, ...(images && { images }) }
          history.push(message)
          emit({ type: 'message', message: { ...message, ...extra } })
          if (extra.pending || extra.guide) stop = true
        }
        if (stop) { emit({ type: 'done', usage: { ...r.usage, limit: llm.context } }); break }
      }
    } catch (err) {
      if (!gone.signal.aborted) {
        console.error('[ui_backend] assistant:', err.message)
        emit({ type: 'error', offline: err instanceof Offline, message: err.name === 'TimeoutError' ? 'The assistant took too long.' : err.message })
      }
    } finally {
      chats -= 1
    }
    res.end()
  })

  return router
}
