import { stepAt } from '../../lib/assistant'
import { Btn, Spinner } from '../ui/Btn'
import { CheckIcon, XIcon } from '../ui/Icons'

// The steps of a card. Only the current one has buttons, and each needs its own click.
export function StepList({ m, disabled, onConfirm, onDecline }) {
  const { steps } = m.card
  const results = m.results ?? []
  const now = stepAt(m)
  // A step still running after the user typed something else
  const running = m.sending ? steps[results.length] : null
  let no = 0
  return (
    <ol className="as-steps">
      {steps.map((s, i) => {
        const r = results[i]
        const current = s === now || s === running
        const n = s.auto ? null : ++no
        return (
          <li key={i} className={`as-step ${current ? 'as-now' : r ? '' : 'as-left'}`} aria-current={current ? 'step' : undefined}>
            {r ? (r.ok ? <CheckIcon size={14} style={{ color: 'var(--success)' }} /> : <XIcon size={14} style={{ color: 'var(--danger)' }} />)
              : s === running ? <Spinner /> : <span className="as-num">{n ?? '·'}</span>}
            <span>{s.title}{s.of ? ` ${s.n} of ${s.of}` : ''}</span>
            {r && !r.ok && <small role="alert" style={{ color: 'var(--danger)' }}>{r.message}</small>}
            {s === now && !running && !s.auto && (
              <>
                {s.note && <small>{s.note}</small>}
                {s.clear && <small style={{ color: 'var(--warning)' }}>Is the area around the robot clear?</small>}
                <div className="as-row">
                  <Btn solid disabled={disabled} onClick={() => onConfirm(m)}>{s.button}</Btn>
                  <Btn disabled={disabled} onClick={() => onDecline(m)}>Cancel</Btn>
                </div>
              </>
            )}
          </li>
        )
      })}
    </ol>
  )
}
