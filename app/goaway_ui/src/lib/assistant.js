// The assistant's conversation. A message is what the LLM gets ({ role, content, images?,
// tool_calls?, tool_name? }) plus what only the page shows: id, thinking, secs, and on a tool's
// message the card, ask or guide with pending (it waits for the user) and result. A card of steps
// also has results, one { ok, message } for each step that ran, and sending while one runs.
// From htxgrrt_c2's src/c2_ui/src/lib/assistant.js.
import { landingUnknown } from '../../server/skills.js'

let seq = 0
export const withId = (m) => ({ ...m, id: `a${++seq}` })

const KEEP = ['role', 'content', 'images', 'tool_calls', 'tool_name']
export const MAX_IMAGES = 3   // as the server keeps (MAX_IMAGES in server/assistant.js)
const GONE = '\n(The pictures of this message are no longer attached. To say anything about them, look again or ask for the screenshot again.)'
export function toWire(messages) {
  const out = messages.filter((m) => !m.draft).map((m) => Object.fromEntries(KEEP.filter((k) => m[k] !== undefined).map((k) => [k, m[k]])))
  let images = 0
  for (const m of out.toReversed()) {
    images += m.images?.length ?? 0
    if (m.images && images > MAX_IMAGES) { delete m.images; m.content += GONE }
  }
  return out
}

// One line of the server's answer applied to the messages. The reply being written is a draft.
// asked: when the wait for this reply began, so its time matches what the user saw.
export function apply(messages, e, now = Date.now(), asked = now) {
  const last = messages.at(-1)
  const draft = last?.draft ? last : null
  const rest = draft ? messages.slice(0, -1) : messages
  if (e.type === 'thinking' || e.type === 'text') {
    const m = draft ?? withId({ role: 'assistant', content: '', thinking: '', since: asked, draft: true })
    if (e.type === 'thinking') return [...rest, { ...m, thinking: m.thinking + e.text }]
    return [...rest, { ...m, content: m.content + e.text, secs: m.secs ?? (now - m.since) / 1000 }]
  }
  if (e.type === 'message') {
    if (e.message.role !== 'assistant') return [...rest, withId(e.message)]
    const { thinking = '', since = now, secs, id } = draft ?? {}
    return [...rest, { ...withId(e.message), ...(id && { id }), thinking, secs: secs ?? (now - since) / 1000 }]
  }
  return messages
}

// Stopped or cut off: what was written so far stays, an empty draft goes
export function closeDraft(messages) {
  const last = messages.at(-1)
  if (!last?.draft) return messages
  const rest = messages.slice(0, -1)
  const { draft: _draft, since: _since, ...m } = last
  return m.content ? [...rest, m] : rest
}

export const waiting = (messages) => messages.some((m) => m.pending)
export const settle = (messages, id, content, result) => messages.map((m) => (m.id === id ? { ...m, content, result, pending: false } : m))

const nameOf = (step) => (step.of ? `${step.title} (${step.n} of ${step.of})` : step.title)
// The step to do next, undefined once the list is over
export const stepAt = (m) => (m.result ? undefined : m.card.steps[m.results?.length ?? 0])

// What the LLM reads about a card of steps. end: why the rest is not done, 'cancelled' | 'message' | undefined
export function stepsSaid(m, end) {
  const results = m.results ?? []
  const names = (l) => l.map(nameOf).join(', ')
  const done = m.card.steps.filter((_, i) => results[i]?.ok)
  const bad = results.findIndex((r) => !r.ok)
  let rest = m.card.steps.slice(results.length)
  const out = [done.length ? `Done, as the robot reported: ${names(done)}.` : 'Nothing was done.']
  if (done.some(landingUnknown)) out.push('It started in WALK, where a caught fall looks the same as a good landing: say that it is back in WALK, not that it landed well.')
  if (bad >= 0) out.push(`Failed: ${nameOf(m.card.steps[bad])}: ${results[bad].message}.`)
  if (m.sending) { out.push(`Still running, result not known yet: ${nameOf(rest[0])}.`); rest = rest.slice(1) }
  if (end === 'message') out.push('The user wrote a message instead of going on.')
  if (rest.length) out.push(`${end === 'cancelled' ? 'The user cancelled the rest' : 'Not started'}: ${names(rest)}.`)
  return out.join(' ')
}

// A step is over. The list goes on, or ends after the last, a failed one, or a message typed meanwhile.
export function finishStep(m, result) {
  const next = { ...m, results: [...(m.results ?? []), result], sending: false }
  if (m.pending && result.ok && next.results.length < m.card.steps.length) return next
  const all = next.results.length === m.card.steps.length && next.results.every((r) => r.ok)
  const dropped = !m.pending && !all
  return {
    ...next, pending: false, content: stepsSaid(next, dropped ? 'message' : undefined),
    result: dropped && result.ok ? { skipped: true } : { ok: all, message: all ? 'All done' : result.message },
  }
}

// The user typed something else: open cards and questions are over
export const dropPending = (messages) => messages.map((m) => (m.pending
  ? { ...m, pending: false, result: { skipped: true }, content: m.card?.kind === 'steps' ? stepsSaid(m, 'message') : 'The user did not choose, and wrote a message instead.' } : m))

export const TOOL_TEXT = { look: 'Taking a picture', do_skills: 'Planning the steps' }

// A reply's text as blocks: { code } or { parts: [{ text, style? }] }. Shown as text, never as HTML.
export function blocksOf(text) {
  return text.split(/```/).map((part, i) => {
    if (i % 2) return { code: part.replace(/^[\w+-]*\n/, '').trimEnd() }
    const parts = part.trim().split(/(\*\*[^*\n]+\*\*|`[^`\n]+`|^#{1,6} .+$|^\s*[-*] )/m).filter(Boolean).map((s) => {
      if (/^\*\*[^*]+\*\*$/.test(s)) return { text: s.slice(2, -2), style: 'b' }
      if (/^`[^`]+`$/.test(s)) return { text: s.slice(1, -1), style: 'code' }
      if (/^#{1,6} /.test(s)) return { text: s.replace(/^#+ /, '').replaceAll('**', ''), style: 'b' }
      if (/^\s*[-*] $/.test(s)) return { text: '• ' }
      return { text: s }
    })
    return { parts }
  }).filter((b) => b.code || b.parts?.length)
}

// The messages the user sent, newest last, for the arrow keys in the input box
const MAX_SENT = 50
export function remember(sent, message) {
  const last = sent.at(-1)
  if (last?.text === message.text && !last.images.length && !message.images.length) return sent
  return [...sent, message].slice(-MAX_SENT)
}

// One step through them (step -1: older, 1: newer). now: null, or { at, draft } while browsing.
// Returns { now, show }, past the newest the unsent draft again, or null at the oldest.
export function recall(sent, now, step, box) {
  const at = (now ? now.at : sent.length) + step
  if (at < 0 || (!now && step > 0)) return null
  const draft = now ? now.draft : box
  return at >= sent.length ? { now: null, show: draft } : { now: { at, draft }, show: sent[at] }
}

// The floating panel kept inside the window
export const MIN = { w: 340, h: 360 }
export function fit({ x, y, w, h }, view) {
  const width = Math.min(Math.max(MIN.w, w), view.width)
  const height = Math.min(Math.max(MIN.h, h), view.height)
  return { x: Math.min(Math.max(0, x), view.width - width), y: Math.min(Math.max(0, y), view.height - height), w: width, h: height }
}

// The box after dragging an edge or corner (dir: some of n, s, e, w) by dx, dy
export function resized(box, dir, dx, dy, view) {
  let { x, y, w, h } = box
  if (dir.includes('e')) w = Math.min(Math.max(MIN.w, w + dx), view.width - x)
  if (dir.includes('s')) h = Math.min(Math.max(MIN.h, h + dy), view.height - y)
  if (dir.includes('w')) { const right = x + w; x = Math.min(Math.max(0, x + dx), right - MIN.w); w = right - x }
  if (dir.includes('n')) { const bottom = y + h; y = Math.min(Math.max(0, y + dy), bottom - MIN.h); h = bottom - y }
  return { x, y, w, h }
}
