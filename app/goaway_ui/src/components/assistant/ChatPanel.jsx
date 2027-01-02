import { useCallback, useEffect, useLayoutEffect, useRef, useState } from 'react'
import { fit, MAX_IMAGES, recall, resized, TOOL_TEXT } from '../../lib/assistant'
import { chatArea, FOOTER_H, RAIL_W } from '../../lib/layout'
import { assistantHealth } from '../../services/assistant'
import { ExpandIcon, PlusIcon, StopIcon, WarnIcon, XIcon } from '../ui/Icons'
import { Btn } from '../ui/Btn'
import { ChatMessage, Dots } from './ChatMessage'

const BOX_KEY = 'goaway.assistantBox'
const HEALTH_MS = 10000
const MAX_SIDE = 1600
const NEARLY_FULL = 0.8
const EXAMPLES = ['How is the robot?', 'What are you looking at?', 'Stand up', 'How do I drive it?', "Why can't I use the robot?"]
const EDGES = {
  n: { top: 0, left: 10, right: 10, height: 6, cursor: 'ns-resize' }, s: { bottom: 0, left: 10, right: 10, height: 6, cursor: 'ns-resize' },
  w: { left: 0, top: 10, bottom: 10, width: 6, cursor: 'ew-resize' }, e: { right: 0, top: 10, bottom: 10, width: 6, cursor: 'ew-resize' },
  nw: { left: 0, top: 0, width: 12, height: 12, cursor: 'nwse-resize' }, se: { right: 0, bottom: 0, width: 14, height: 14, cursor: 'nwse-resize' },
  ne: { right: 0, top: 0, width: 12, height: 12, cursor: 'nesw-resize' }, sw: { left: 0, bottom: 0, width: 12, height: 12, cursor: 'nesw-resize' },
}

// Down to the footer: the ESTOP stays free
const windowSize = () => chatArea({ width: window.innerWidth, height: window.innerHeight })
const firstBox = () => {
  try {
    const b = JSON.parse(localStorage.getItem(BOX_KEY))
    if (b && ['x', 'y', 'w', 'h'].every((k) => Number.isFinite(b[k]))) return { ...b, x: Math.max(b.x, RAIL_W + 12) }
  } catch { /* none saved */ }
  const v = windowSize()
  return { x: RAIL_W + 12, y: v.height - 656, w: 440, h: 640 }
}

// A picture as base64 JPEG, no side over MAX_SIDE
async function toJpeg(file) {
  const bmp = await createImageBitmap(file)
  const k = Math.min(1, MAX_SIDE / Math.max(bmp.width, bmp.height))
  const canvas = document.createElement('canvas')
  canvas.width = Math.round(bmp.width * k)
  canvas.height = Math.round(bmp.height * k)
  const g = canvas.getContext('2d')
  g.fillStyle = '#fff'
  g.fillRect(0, 0, canvas.width, canvas.height)
  g.drawImage(bmp, 0, 0, canvas.width, canvas.height)
  bmp.close()
  return canvas.toDataURL('image/jpeg', 0.88).split(',')[1]
}

// The assistant's chat: floats over the page, moved by its header, resized by its edges, or full screen.
// It keeps the focus: outside it, the arrow keys drive the robot.
export function ChatPanel({ chat, onClose, onGuide }) {
  const { messages, busy, tool, error, usage } = chat
  const first = messages.find((m) => m.pending && m.card)   // cards go one after the other
  const running = messages.some((m) => m.sending && m.card.kind === 'steps')
  const [box, setBox] = useState(() => fit(firstBox(), windowSize()))
  const [full, setFull] = useState(false)
  const [text, setText] = useState('')
  const [images, setImages] = useState([])   // pasted, not sent yet
  const [picError, setPicError] = useState('')
  const [health, setHealth] = useState(null)
  const logRef = useRef(null)
  const inputRef = useRef(null)
  const atEnd = useRef(true)
  const browse = useRef(null)   // where the arrow keys are in the sent messages
  const caretToEnd = useRef(false)

  useEffect(() => { try { localStorage.setItem(BOX_KEY, JSON.stringify(box)) } catch { /* not kept */ } }, [box])
  useEffect(() => {
    const onSize = () => setBox((b) => fit(b, windowSize()))
    window.addEventListener('resize', onSize)
    return () => window.removeEventListener('resize', onSize)
  }, [])
  useEffect(() => {
    let stop = false
    const read = () => assistantHealth().catch(() => ({ ok: false })).then((h) => { if (!stop) setHealth(h) })
    read()
    const t = setInterval(read, HEALTH_MS)
    return () => { stop = true; clearInterval(t) }
  }, [])
  const focus = () => inputRef.current?.focus()
  const then = (act) => { act(); focus() }   // after any click the keys go to the text box
  useEffect(focus, [])
  useLayoutEffect(() => { if (atEnd.current && logRef.current) logRef.current.scrollTop = logRef.current.scrollHeight }, [messages, busy, error, box, full])
  useLayoutEffect(() => {
    const el = inputRef.current
    if (el) { el.style.height = 'auto'; el.style.height = `${el.scrollHeight + 2}px` }
    if (el && caretToEnd.current) { el.setSelectionRange(text.length, text.length); el.scrollTop = el.scrollHeight }
    caretToEnd.current = false
  }, [text])

  // Dragging the header moves it, an edge resizes it
  const drag = useCallback((e, dir) => {
    if (e.button !== 0) return
    e.preventDefault()
    const el = e.currentTarget
    const from = { x: e.clientX, y: e.clientY }
    const start = box
    el.setPointerCapture(e.pointerId)
    const onMove = (me) => {
      const dx = me.clientX - from.x
      const dy = me.clientY - from.y
      setBox(dir ? resized(start, dir, dx, dy, windowSize()) : fit({ ...start, x: start.x + dx, y: start.y + dy }, windowSize()))
    }
    const onUp = () => {
      el.removeEventListener('pointermove', onMove)
      el.removeEventListener('pointerup', onUp)
      el.removeEventListener('pointercancel', onUp)
    }
    el.addEventListener('pointermove', onMove)
    el.addEventListener('pointerup', onUp)
    el.addEventListener('pointercancel', onUp)
  }, [box])

  const attach = async (files) => {
    setPicError('')
    browse.current = null
    try {
      const added = await Promise.all(files.map(toJpeg))
      setImages((l) => { if (l.length + added.length > MAX_IMAGES) setPicError(`Up to ${MAX_IMAGES} pictures at a time.`); return [...l, ...added].slice(0, MAX_IMAGES) })
    } catch { setPicError("That picture can't be read.") }
  }
  const onPaste = (e) => {
    const files = [...e.clipboardData.files].filter((f) => f.type.startsWith('image/'))
    if (files.length) { e.preventDefault(); attach(files) }
  }
  const submit = () => {
    if (busy || (!text.trim() && !images.length)) return
    atEnd.current = true
    if (!chat.send(text.trim() || 'What does this screenshot show?', images)) return
    setText(''); setImages([]); setPicError('')
    browse.current = null
  }
  // Up and Down bring back sent messages, unless the caret is inside the text
  const onInputKey = (e) => {
    if (e.nativeEvent.isComposing) return
    if (e.key === 'Enter' && !e.shiftKey) { e.preventDefault(); submit(); return }
    if ((e.key !== 'ArrowUp' && e.key !== 'ArrowDown') || e.shiftKey || e.ctrlKey || e.altKey || e.metaKey) return
    const { selectionStart: from, selectionEnd: to } = e.currentTarget
    if (from !== to || !(from === 0 || (browse.current && from === text.length))) return
    const next = recall(chat.sent.current, browse.current, e.key === 'ArrowUp' ? -1 : 1, { text, images })
    if (!next && !browse.current) return
    e.preventDefault()
    if (!next) return
    browse.current = next.now
    caretToEnd.current = next.show.text !== text
    setText(next.show.text); setImages(next.show.images); setPicError('')
  }
  const onKeyDown = (e) => {
    // The arrow keys drive the robot
    e.stopPropagation()
    if (e.key === 'Escape' && full) setFull(false)
  }
  const down = health && !health.ok
  const icon = { padding: 0, width: 28, height: 28, display: 'inline-flex', alignItems: 'center', justifyContent: 'center' }
  const writing = messages.at(-1)?.draft
  return (
    <section
      className={full ? 'as-panel as-full' : 'as-panel'} aria-label="Assistant" tabIndex={-1} onKeyDown={onKeyDown} onPaste={onPaste}
      style={full ? { inset: `0 0 ${FOOTER_H}px` } : { left: box.x, top: box.y, width: box.w, height: box.h }}
    >
      {!full && Object.entries(EDGES).map(([dir, style]) => <div key={dir} className="as-edge" data-edge={dir} style={style} onPointerDown={(e) => drag(e, dir)} />)}
      <div className="as-head" onPointerDown={(e) => { if (!full && !e.target.closest('button')) drag(e, null) }} onDoubleClick={(e) => { if (!e.target.closest('button')) setFull((v) => !v) }}>
        <b>Goaway Assistant</b>
        <Btn small icon={PlusIcon} disabled={!messages.length && !busy} title="Forget this conversation and start again" onClick={() => then(chat.reset)}>New chat</Btn>
        <button className="btn-icon" style={icon} aria-pressed={full} aria-label={full ? 'Leave full screen' : 'Full screen'} title={full ? 'Leave full screen (Esc)' : 'Full screen'} onClick={() => then(() => setFull((v) => !v))}><ExpandIcon size={14} /></button>
        <button className="btn-icon" style={icon} aria-label="Close the assistant" title="Close: the conversation stays" onClick={onClose}><XIcon size={12} /></button>
      </div>

      <div ref={logRef} className="as-log" onScroll={(e) => { const el = e.currentTarget; atEnd.current = el.scrollHeight - el.scrollTop - el.clientHeight < 60 }}>
        <div className="as-col">
          {!messages.length && (
            <>
              <span>Ask about the robot, have it do its skills, or ask how something is done.</span>
              <div className="as-row">{EXAMPLES.map((q) => <button key={q} className="as-option" disabled={busy || down} onClick={() => then(() => chat.send(q))}>{q}</button>)}</div>
            </>
          )}
          {messages.map((m) => (
            <ChatMessage
              key={m.id} m={m} busy={busy} waits={m !== first || (running && !m.sending)} onGuide={onGuide} onClosed={focus}
              onConfirm={(x) => then(() => chat.confirm(x))} onDecline={(x) => then(() => chat.decline(x))}
              onAnswer={(x, answer) => then(() => chat.decide(x.id, `The user chose: ${answer}. Nothing has been done yet: if this asks for a command, call its tool now.`, { answer }))}
            />
          ))}
          {busy && !writing && <span className="as-state" role="status"><span>{tool ? TOOL_TEXT[tool] ?? 'Working' : 'Thinking'}<Dots /></span></span>}
          {error && (
            <div className="as-row" role="alert" style={{ fontSize: 12.5, color: 'var(--danger)' }}>
              <WarnIcon size={15} />
              <span style={{ flex: 1, minWidth: 160 }}>{error.offline ? 'The assistant is not reachable. Its LLM server may be off.' : error.message}</span>
              <Btn small disabled={busy} onClick={() => then(chat.retry)}>Try again</Btn>
            </div>
          )}
        </div>
      </div>

      <div className="as-form">
        <div className="as-col">
          {down && !error && <span className="as-state" role="status" style={{ color: 'var(--warning)' }}><WarnIcon size={14} />The LLM server is off, so the assistant can&apos;t answer now.</span>}
          {health?.ok && !health.loaded && <span className="as-state">The first answer takes longer: the model is not loaded yet.</span>}
          {usage && usage.prompt + usage.written > usage.limit * NEARLY_FULL && <span className="as-state">This conversation is long: its oldest messages are left out. Start a new chat for a new topic.</span>}
          {picError && <span className="as-state" role="alert" style={{ color: 'var(--danger)' }}>{picError}</span>}
          {images.length > 0 && (
            <div className="as-row">
              {images.map((src, i) => (
                <span key={i} className="as-thumb">
                  <img src={`data:image/jpeg;base64,${src}`} alt={`Screenshot ${i + 1}`} />
                  <button aria-label={`Remove screenshot ${i + 1}`} onClick={() => then(() => { browse.current = null; setImages((l) => l.filter((_, k) => k !== i)) })}><XIcon size={10} /></button>
                </span>
              ))}
            </div>
          )}
          <div style={{ display: 'flex', gap: 8, alignItems: 'flex-end' }}>
            <textarea
              ref={inputRef} rows={1} value={text} aria-label="Message" placeholder="Ask, or paste a screenshot"
              onChange={(e) => { browse.current = null; setText(e.target.value) }}
              onKeyDown={onInputKey}
            />
            {busy
              ? <Btn icon={StopIcon} style={{ height: 40 }} onClick={() => then(chat.stop)}>Stop</Btn>
              : <Btn solid style={{ height: 40, padding: '0 16px' }} disabled={!text.trim() && !images.length} onClick={submit}>Send</Btn>}
          </div>
          <span className="as-note">Goaway Assistant is AI and can make mistakes.</span>
        </div>
      </div>
    </section>
  )
}
