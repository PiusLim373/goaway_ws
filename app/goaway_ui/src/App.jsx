import { useState, useEffect, useRef } from 'react'
import { useRos } from './hooks/useRos'
import { useKeyboard } from './hooks/useKeyboard'
import { useTopicActivity } from './hooks/useTopicActivity'
import { lichtblickUrl } from './services/lichtblick'
import { usePause } from './hooks/usePause'
import { useRestart } from './hooks/useRestart'
import { FOOTER_H } from './lib/layout'
import { Footer } from './components/shell/Footer'
import { Header } from './components/shell/Header'
import { Rail } from './components/shell/Rail'
import { SettingsPage } from './components/settings/SettingsPage'
import { Toast } from './components/ui/Toast'
import { ResizeHandle } from './components/ui/ResizeHandle'
import { QuadrupedWidget } from './components/widgets/QuadrupedWidget'
import { MappingPage } from './components/MappingPage'
import { Assistant } from './components/assistant/Assistant'

const DASHBOARD_URL = lichtblickUrl('dashboard_layout.json')

export default function App() {
  const [theme, setTheme] = useState(() => localStorage.getItem('theme') || 'dark')

  useEffect(() => {
    document.documentElement.className = theme === 'light' ? 'light' : ''
    localStorage.setItem('theme', theme)
  }, [theme])

  const { connected } = useRos()
  const { heldKeys }  = useKeyboard()
  const { busy, toast: restartToast, restart } = useRestart()
  const { error: pauseError, setPaused } = usePause()
  const toast = pauseError ? { message: pauseError, tone: 'warn' } : restartToast
  // Not persisted: a reload opens the dashboard, ?page=mapping that page.
  const [page, setPage] = useState(() => (
    new URLSearchParams(window.location.search).get('page') === 'mapping' ? 'mapping' : 'dashboard'))

  // null: never opened, so it isn't mounted and subscribes to nothing
  const [chatOpen, setChatOpen] = useState(null)

  // Lichtblick's share of the width. Not persisted.
  const mainRef = useRef(null)
  const [lichtblickPct, setLichtblickPct] = useState(0.6)

  // Subscribed once for the whole app and passed down: the header's battery and the
  // quadruped widget read the same message, whichever page is open.
  const { active: statusActive, lastMsg: status } = useTopicActivity(
    '/robot_main_status', 'htxgrrt_msgs/RobotMainStatus', 1000
  )
  // Latched, but slow to arrive: listened to from the start, for the chat
  const { lastMsg: mission } = useTopicActivity('/mission_executor/report', 'std_msgs/String')

  const isPaused = status?.is_paused ?? true   // assume paused until told otherwise
  const battery = statusActive ? status?.battery_percentage : undefined

  return (
    <div
      style={{
        width: '100vw',
        height: '100vh',
        display: 'flex',
        flexDirection: 'column',
        background: 'var(--bg)',
        overflow: 'hidden',
      }}
    >
      <Header
        connected={connected}
        battery={battery}
        c2Status={statusActive ? status?.c2_status || undefined : undefined}
      />

      <div style={{ flex: 1, minHeight: 0, display: 'flex' }}>
      <Rail page={page} onPage={setPage} chatOpen={Boolean(chatOpen)} onChat={() => setChatOpen((v) => !v)} />

      {/* Dashboard: Lichtblick (robot model, sensors) | quadruped control */}
      {page === 'dashboard' && (
      <div ref={mainRef} style={{ flex: 1, minWidth: 0, minHeight: 0, display: 'flex', flexDirection: 'row', overflow: 'hidden' }}>
        <div style={{ width: `${lichtblickPct * 100}%`, flexShrink: 0, overflow: 'hidden' }}>
          <iframe
            src={DASHBOARD_URL}
            title="Lichtblick"
            style={{ width: '100%', height: '100%', border: 'none' }}
          />
        </div>

        <ResizeHandle
          direction="h"
          containerRef={mainRef}
          onResize={setLichtblickPct}
          min={0.25}
          max={0.85}
        />

        <div style={{ flex: 1, minWidth: 0, overflow: 'hidden' }}>
          <QuadrupedWidget
            heldKeys={heldKeys}
            status={status}
            statusActive={statusActive}
            blocked={!isPaused}
            onPause={() => setPaused(true)}
          />
        </div>
      </div>
      )}

      {page === 'mapping' && (
        <MappingPage heldKeys={heldKeys} status={status} statusActive={statusActive} isPaused={isPaused} />
      )}

      {page === 'settings' && <SettingsPage theme={theme} onTheme={setTheme} busy={busy} onRestart={restart} />}
      </div>

      <Footer pause={{ paused: isPaused, canUnpause: statusActive && status?.robot_mode === 'balance_stand', onPause: setPaused }} />

      <div style={{ position: 'fixed', right: 16, bottom: FOOTER_H + 12, zIndex: 60 }}>
        <Toast visible={toast !== null} message={toast?.message ?? ''} tone={toast?.tone} />
      </div>
      {chatOpen !== null && <Assistant open={chatOpen} onOpen={setChatOpen} status={status} statusActive={statusActive} mission={mission} />}
    </div>
  )
}
