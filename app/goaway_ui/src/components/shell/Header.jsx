import { usePing } from '../../hooks/usePing'
import { BatteryIcon, RefreshIcon } from '../ui/Icons'
import { Clock } from './Clock'

const GOOD = 'var(--success)'
const FAIR = 'var(--warning)'
const BAD = 'var(--danger)'
const batteryColor = (pct) => (pct > 50 ? GOOD : pct > 20 ? FAIR : BAD)
const pingColor = (ms) => (ms < 50 ? GOOD : ms < 150 ? FAIR : BAD)

// undefined = not probed yet, null = no reply, number = ms
function pingLabel(name, value, hint) {
  if (value === null) return `${name} — no reply${hint ? ` (${hint})` : ''}`
  if (typeof value === 'number') return `${name} ${value} ms`
  return `${name} —`
}

const C2_TONE = { connected: GOOD, bypassed: FAIR, connecting: BAD }
const item = { display: 'inline-flex', alignItems: 'center', gap: 6, fontSize: 12 }

// The look of htxgrrt_c2's header. c2Status: RobotMainStatus.c2_status (connecting | connected |
// bypassed), undefined = no feed.
export function Header({ connected, battery, c2Status }) {
  const { api: apiPing, ros: rosPing } = usePing(5000)
  // A silent rosbridge is the failure the HTTP figure cannot see, so it colours the readout
  // even while the link itself is healthy.
  const pingDown = apiPing === null || rosPing === null
  const link = connected ? 'var(--accent-blue)' : BAD
  const c2 = C2_TONE[c2Status] ?? 'var(--text-dim)'

  return (
    <header
      style={{
        display: 'flex', alignItems: 'center', gap: 16, padding: '8px 14px', flexShrink: 0,
        borderBottom: '1px solid var(--border)', background: 'var(--panel-bg)',
      }}
    >
      <img src="/htx_logo.png" alt="HTX" style={{ height: 22 }} />
      <span className="val-mono" style={{ fontSize: 13, letterSpacing: 1 }}>GOAWAY</span>
      <span style={{ flex: 1 }} />

      <span className="val-mono" style={{ ...item, color: link }}>
        <span style={{ width: 8, height: 8, borderRadius: '50%', background: link }} />
        {connected ? 'Connected' : 'Disconnected'}
      </span>

      {/* Link round trip to ui_backend, refreshed every 5 s */}
      <span
        className="val-mono"
        style={{ ...item, color: pingDown ? BAD : typeof apiPing === 'number' ? pingColor(apiPing) : 'var(--text-dim)' }}
        title={[
          pingLabel('api', apiPing),
          pingLabel('ros', rosPing, 'rosbridge may need restarting, see Settings'),
        ].join('\n')}
      >
        <RefreshIcon size={13} />{typeof apiPing === 'number' ? `${apiPing} ms` : '--'}
      </span>

      <span
        className="val-mono"
        style={{ ...item, fontSize: 11, padding: '1px 8px', borderRadius: 999, color: c2, border: `1px solid color-mix(in srgb, ${c2} 45%, transparent)` }}
        title={c2Status ? `C2 fleet server: ${c2Status}` : 'No C2 status (robot_agent)'}
      >
        C2 {c2Status ?? '--'}
      </span>

      <span
        className="val-mono"
        style={{ ...item, color: battery === undefined ? 'var(--text-dim)' : batteryColor(battery) }}
        title={battery === undefined ? 'No robot_main_status feed' : `Battery ${battery}%`}
      >
        <BatteryIcon size={17} level={battery ?? 0} />{battery === undefined ? '--' : `${battery}%`}
      </span>

      <Clock />
    </header>
  )
}
