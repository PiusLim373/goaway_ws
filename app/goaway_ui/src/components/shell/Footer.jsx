import { callService } from '../../services/rosbridge'
import { FOOTER_H } from '../../lib/layout'
import { PauseIcon, PlayIcon, WarnIcon } from '../ui/Icons'

const ESTOP_W = 324

// damp: Unitree's Damp, or HTX's Damping, whichever locomotion is active
function estop() {
  callService(
    'damp',
    (res) => console.log('[ESTOP] damp result:', res),
    (err) => console.error('[ESTOP] damp error:', err)
  )
}

// A quarter of the ESTOP. PAUSE always works; the robot takes UNPAUSE only in WALK.
function PauseButton({ paused, canUnpause, onPause }) {
  const off = paused && !canUnpause
  const Icon = paused ? PlayIcon : PauseIcon
  return (
    <button
      // Blurred, so that Space doesn't press it again
      onClick={(e) => { e.currentTarget.blur(); onPause(!paused) }}
      disabled={off}
      data-guide="footer.pause"
      className="footer-pause"
      style={{ width: ESTOP_W / 4 }}
      title={off ? 'Unpause works only in WALK'
        : paused ? 'Navigation takes over: the robot may start moving at once'
        : 'Take the robot over from navigation'}
    >
      <Icon size={13} strokeWidth={3} fill={paused ? 'currentColor' : 'none'} />
      {paused ? 'UNPAUSE' : 'PAUSE'}
    </button>
  )
}

// The ESTOP, always in reach and in the middle: nothing that floats over the page covers it
// (lib/layout.js). pause: PauseButton's props, left out where the page has its own button.
export function Footer({ pause }) {
  return (
    <footer
      className="flex-shrink-0"
      style={{ display: 'grid', gridTemplateColumns: '1fr auto 1fr', alignItems: 'center', columnGap: 24, height: FOOTER_H, background: 'var(--panel-bg)', borderTop: '1px solid var(--border)' }}
    >
      <button
        onClick={estop}
        data-guide="estop"
        className="flex items-center justify-center gap-2 rounded font-medium"
        style={{
          gridColumn: 2,
          width: ESTOP_W,
          fontFamily: 'var(--font-mono)',
          fontSize: 13,
          letterSpacing: '0.08em',
          padding: '10px 0',
          background: '#DC2626',
          color: '#ffffff',
          border: 'none',
          cursor: 'pointer',
          transition: 'background 0.1s',
        }}
        onMouseEnter={(e) => { e.currentTarget.style.background = '#B91C1C' }}
        onMouseLeave={(e) => { e.currentTarget.style.background = '#DC2626' }}
        title="Send damp command — all quadruped motors will be disabled and robot will fall"
      >
        <WarnIcon size={17} />
        ESTOP — DAMP ALL MOTORS
      </button>
      {pause && <PauseButton {...pause} />}
    </footer>
  )
}
