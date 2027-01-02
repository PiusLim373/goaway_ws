import { useState } from 'react'
import { REBOOT_CONFIRM } from '../../services/reboot'
import { Btn, Spinner } from '../ui/Btn'
import { MoonIcon, RefreshIcon, SunIcon } from '../ui/Icons'
import { Card, Page, Segmented } from '../ui/Page'
import { WarningModal } from '../ui/WarningModal'

const THEMES = [
  { id: 'dark', label: 'Dark', icon: MoonIcon },
  { id: 'light', label: 'Light', icon: SunIcon },
]
// Cheapest first. Every target must also exist in ui_backend.js's REBOOT_TARGETS and
// reboot_manager.py's TARGETS.
const RESTARTS = [
  { target: 'rosbridge', label: 'rosbridge', hint: 'Live data only. The robot and its odometry keep running.' },
  { target: 'fastlio', label: 'FAST_LIO', hint: 'A fresh FAST_LIO map, odometry carries on. Keep the robot still.' },
  { target: 'goaway_ws', label: 'goaway_ws', hint: 'The whole robot software, about a minute. Lie the robot down first.' },
]

function Row({ label, hint, children }) {
  return (
    <div style={{ display: 'flex', alignItems: 'center', gap: 16, flexWrap: 'wrap' }}>
      <div style={{ display: 'flex', flexDirection: 'column', gap: 2, flex: 1, minWidth: 220 }}>
        <span style={{ fontSize: 12.5, color: 'var(--text-h)' }}>{label}</span>
        <span style={{ fontSize: 11.5, color: 'var(--text-dim)', lineHeight: 1.4 }}>{hint}</span>
      </div>
      {children}
    </div>
  )
}

// busy: the target restarting now, or null
export function SettingsPage({ theme, onTheme, busy, onRestart }) {
  const [asked, setAsked] = useState(null)
  return (
    <Page title="Settings" subtitle="How this page looks, and restarting the robot's software." width={820}>
      <Card title="Appearance">
        <Row label="Theme" hint="Applies to this browser only.">
          <Segmented label="Theme" value={theme} options={THEMES} onChange={onTheme} />
        </Row>
      </Card>
      <div data-guide="settings.system">
        <Card title="Restart" hint="One at a time. Each asks first.">
          {RESTARTS.map(({ target, label, hint }) => (
            <Row key={target} label={label} hint={hint}>
              <Btn icon={busy === target ? Spinner : RefreshIcon} disabled={busy !== null} aria-label={`Restart ${label}`} onClick={() => setAsked(target)}>
                {busy === target ? 'Restarting…' : 'Restart'}
              </Btn>
            </Row>
          ))}
        </Card>
      </div>
      <WarningModal
        open={asked !== null}
        heading="SYSTEM REBOOT"
        title={REBOOT_CONFIRM[asked]?.title}
        body={REBOOT_CONFIRM[asked]?.body}
        onCancel={() => setAsked(null)}
        onConfirm={() => { setAsked(null); onRestart(asked) }}
      />
    </Page>
  )
}
