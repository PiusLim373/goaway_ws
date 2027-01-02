import { useCallback, useEffect, useRef, useState } from 'react'
import { apply, closeDraft, dropPending, finishStep, remember, settle, stepAt, stepsSaid, toWire, waiting, withId } from '../lib/assistant'
import { runStep } from '../lib/stepRunner'
import { runCard, sendCommand, streamChat } from '../services/assistant'

// The assistant's conversation and its open cards, from htxgrrt_c2. stateNow(): the robot's live
// snapshot (lib/robotState.js), sent along with each question. onGuide(guide, message id): the
// assistant started an on-screen guide.
export function useAssistant({ stateNow, onGuide }) {
  const [messages, setMessages] = useState([])
  const [busy, setBusy] = useState(false)
  const [tool, setTool] = useState(null)   // the tool running now
  const [error, setError] = useState(null)   // { message, offline }
  const [usage, setUsage] = useState(null)
  const list = useRef(messages)
  const live = useRef(null)   // the AbortController of the answer being written
  const sending = useRef(new Set())   // cards whose command is on its way
  const sent = useRef([])   // what the user typed, kept over a new chat
  const calls = useRef({})
  calls.current = { stateNow, onGuide }
  const state = useCallback(() => calls.current.stateNow(), [])

  const put = useCallback((next) => { list.current = next; setMessages(next) }, [])
  const change = useCallback((id, fn) => put(list.current.map((m) => (m.id === id ? fn(m) : m))), [put])

  const run = useCallback(async () => {
    const ctl = new AbortController()
    live.current = ctl
    const mine = () => live.current === ctl
    let asked = Date.now()
    setBusy(true); setError(null)
    try {
      await streamChat({ messages: toWire(list.current), state: state() }, (e) => {
        if (!mine()) return
        setTool(e.type === 'tool' ? e.name : null)
        if (e.type === 'error') setError({ message: e.message, offline: e.offline })
        else if (e.type === 'done') setUsage(e.usage)
        else {
          put(apply(list.current, e, Date.now(), asked))
          if (e.type === 'message') asked = Date.now()
          if (e.message?.guide) calls.current.onGuide(e.message.guide, list.current.at(-1).id)
        }
      }, ctl.signal)
    } catch (err) {
      if (mine() && !ctl.signal.aborted) setError({ message: err instanceof TypeError ? "The robot's web server is not reachable." : err.message })
    }
    if (!mine()) return
    live.current = null
    put(closeDraft(list.current))
    setBusy(false); setTool(null)
  }, [put, state])

  // Also while a skill runs, so "stop" can be typed. false: an answer is on its way.
  const send = useCallback((text, images = []) => {
    if (live.current) return false
    sent.current = remember(sent.current, { text, images })
    put([...dropPending(list.current), withId({ role: 'user', content: text, ...(images.length && { images }) })])
    run()
    return true
  }, [put, run])

  // Once no card or question is open any more, the assistant goes on
  const goOn = useCallback(() => { if (!waiting(list.current) && !live.current) run() }, [run])

  const decide = useCallback((id, content, result) => {
    if (!list.current.some((m) => m.id === id && m.pending)) return
    put(settle(list.current, id, content, result))
    goOn()
  }, [put, goOn])

  // The click on a card: one step of a list, or the whole card
  const confirm = useCallback(async (m) => {
    if (sending.current.has(m.id)) return
    sending.current.add(m.id)
    change(m.id, (x) => ({ ...x, sending: true }))
    const steps = m.card.kind === 'steps'
    const out = steps ? await runStep(stepAt(m), { send: sendCommand, state }) : await runCard(m.card, state)
    sending.current.delete(m.id)
    const open = list.current.some((x) => x.id === m.id && x.pending)
    const said = `${m.card.auto ? '' : 'The user confirmed. '}${out.ok ? 'Done' : 'It did not work'}: ${out.message}.`
    change(m.id, (x) => (steps ? finishStep(x, out) : { ...x, sending: false, pending: false, content: said, result: out }))
    // Typed over meanwhile: the card still shows what happened, but the newer message is being answered
    if (open && !list.current.some((x) => x.id === m.id && x.pending)) goOn()
  }, [change, goOn, state])

  const decline = useCallback((m) => decide(m.id,
    m.card.kind === 'steps' ? stepsSaid(m, 'cancelled') : 'The user cancelled. Nothing was changed.', { declined: true }), [decide])

  // Pausing only stops things (auto), so it doesn't wait for a click
  useEffect(() => {
    if (busy) return
    const m = messages.find((x) => x.pending && x.card && !sending.current.has(x.id))
    if (m && (m.card.auto || (m.card.kind === 'steps' && stepAt(m)?.auto))) confirm(m)
  }, [busy, messages, confirm])

  const note = useCallback((id, content) => change(id, (m) => ({ ...m, content })), [change])
  const stop = useCallback(() => live.current?.abort(), [])
  const retry = useCallback(() => { if (!live.current && list.current.length) run() }, [run])
  const reset = useCallback(() => {
    live.current?.abort()
    live.current = null
    put([]); setBusy(false); setTool(null); setError(null); setUsage(null)
  }, [put])
  useEffect(() => () => live.current?.abort(), [])

  return { messages, busy, tool, error, usage, sent, send, decide, confirm, decline, note, stop, retry, reset }
}
