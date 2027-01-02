import { useEffect, useLayoutEffect, useRef, useState } from 'react'
import { createPortal } from 'react-dom'
import { follow, placeTip, startAt } from '../../lib/guide'
import { chatArea } from '../../lib/layout'
import { Btn } from '../ui/Btn'
import { XIcon } from '../ui/Icons'

const LOOK_MS = 120
const GONE_MS = 1200
const PAD = 5

const find = (at) => [...document.querySelectorAll(`[data-guide="${CSS.escape(at)}"]`)].find((el) => {
  const r = el.getBoundingClientRect()
  return r.width > 0 && r.height > 0 && getComputedStyle(el).visibility !== 'hidden'
}) ?? null
const seen = (at) => Boolean(find(at))

// Blinks the element of one step after the other over the whole page. It never clicks anything.
// onEnd(finished, step number)
export function GuideOverlay({ guide, onEnd }) {
  const { steps } = guide
  const [i, setI] = useState(() => startAt(steps, seen))
  const [rect, setRect] = useState(null)
  const [tip, setTip] = useState({ width: 280, height: 120 })
  const tipRef = useRef(null)
  const missing = useRef(null)
  const shown = useRef(null)
  const end = useRef(onEnd)
  end.current = onEnd

  const step = steps[i]
  const next = () => { if (i + 1 < steps.length) setI(i + 1); else end.current(true, i + 1) }
  const go = useRef(next)
  go.current = next

  useEffect(() => {
    missing.current = null
    const look = () => {
      const el = find(step.at)
      if (el) missing.current = null
      else missing.current ??= Date.now()
      const to = follow(steps, i, seen, missing.current !== null && Date.now() - missing.current > GONE_MS)
      if (to !== i) { setI(to); return }
      if (el && shown.current !== el) { shown.current = el; el.scrollIntoView({ block: 'nearest', inline: 'nearest' }) }
      const r = el?.getBoundingClientRect()
      setRect((old) => (!r ? null : old && ['left', 'top', 'width', 'height'].every((k) => Math.abs(old[k] - r[k]) < 0.5) ? old
        : { left: r.left, top: r.top, width: r.width, height: r.height }))
    }
    look()
    const t = setInterval(look, LOOK_MS)
    return () => clearInterval(t)
  }, [i, step, steps])

  // A click on the element is the step done
  useEffect(() => {
    if (step.next) return undefined
    const onClick = (e) => {
      const el = find(step.at)
      if (!el?.contains(e.target)) return
      // In a card of buttons only a button counts, not the text between them
      if (e.target.closest('button') || !el.querySelector('button')) go.current()
    }
    document.addEventListener('click', onClick, true)
    return () => document.removeEventListener('click', onClick, true)
  }, [step])

  useLayoutEffect(() => {
    const el = tipRef.current
    if (el && (el.offsetWidth !== tip.width || el.offsetHeight !== tip.height)) setTip({ width: el.offsetWidth, height: el.offsetHeight })
  }, [i, rect, tip])

  const view = chatArea({ width: window.innerWidth, height: window.innerHeight })
  const at = rect ? placeTip(rect, tip, view) : { left: (view.width - tip.width) / 2, top: 70 }
  const lastStep = i === steps.length - 1
  return createPortal(
    <>
      {rect && <div className="as-ring" style={{ left: rect.left - PAD, top: rect.top - PAD, width: rect.width + 2 * PAD, height: rect.height + 2 * PAD }} />}
      <div ref={tipRef} className="as-tip" role="status" style={at} onMouseDown={(e) => e.stopPropagation()}>
        <div className="as-tip-head">
          <span>{guide.title}</span>
          <span>{i + 1} of {steps.length}</span>
          <button className="as-plain" aria-label="End the guide" title="End the guide" onClick={() => onEnd(false, i + 1)}><XIcon size={12} /></button>
        </div>
        <div className="as-tip-text">{rect ? step.text : `Looking for the next button. ${step.text}`}</div>
        <div className="as-tip-foot">
          {i > 0 && <Btn small onClick={() => setI(i - 1)}>Back</Btn>}
          <span style={{ flex: 1 }} />
          {step.next || !rect ? <Btn small primary onClick={next}>{lastStep ? 'Done' : 'Next'}</Btn> : <button className="as-plain" onClick={next}>{lastStep ? 'Finish' : 'Skip'}</button>}
        </div>
      </div>
    </>,
    document.body,
  )
}
