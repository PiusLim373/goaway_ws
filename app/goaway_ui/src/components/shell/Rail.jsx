// The left rail, as in htxgrrt_c2 (src/c2_ui/src/components/shell/Rail.jsx): the pages, and at the
// bottom the chat (over any page, so not one itself) and Settings.
import { RAIL_W } from '../../lib/layout'

const ICON = {
  dashboard: (
    <>
      <path d="M3.5 11 12 4l8.5 7" />
      <path d="M5.5 9.5V20h4.5v-5.5h4V20h4.5V9.5" />
    </>
  ),
  mapping: (
    <>
      <path d="M9 4 3 6v14l6-2 6 2 6-2V4l-6 2-6-2Z" />
      <path d="M9 4v14M15 6v14" />
    </>
  ),
  chat: (
    <>
      <path d="M4 5.5A1.5 1.5 0 0 1 5.5 4h13A1.5 1.5 0 0 1 20 5.5v9a1.5 1.5 0 0 1-1.5 1.5H11l-4.5 4v-4h-1A1.5 1.5 0 0 1 4 14.5z" />
      <path d="M8 8.5h8M8 11.8h5" />
    </>
  ),
  settings: (
    <>
      <circle cx="12" cy="12" r="3" />
      <path d="M19.4 15a1.7 1.7 0 0 0 .3 1.8l.1.1a2 2 0 1 1-2.8 2.8l-.1-.1a1.7 1.7 0 0 0-1.8-.3 1.7 1.7 0 0 0-1 1.5V21a2 2 0 1 1-4 0v-.1a1.7 1.7 0 0 0-1.1-1.5 1.7 1.7 0 0 0-1.8.3l-.1.1a2 2 0 1 1-2.8-2.8l.1-.1a1.7 1.7 0 0 0 .3-1.8 1.7 1.7 0 0 0-1.5-1H3a2 2 0 1 1 0-4h.1a1.7 1.7 0 0 0 1.5-1.1 1.7 1.7 0 0 0-.3-1.8l-.1-.1a2 2 0 1 1 2.8-2.8l.1.1a1.7 1.7 0 0 0 1.8.3H9a1.7 1.7 0 0 0 1-1.5V3a2 2 0 1 1 4 0v.1a1.7 1.7 0 0 0 1 1.5 1.7 1.7 0 0 0 1.8-.3l.1-.1a2 2 0 1 1 2.8 2.8l-.1.1a1.7 1.7 0 0 0-.3 1.8V9a1.7 1.7 0 0 0 1.5 1H21a2 2 0 1 1 0 4h-.1a1.7 1.7 0 0 0-1.5 1Z" />
    </>
  ),
}

const TOP = [
  { id: 'dashboard', label: 'Dashboard', guide: 'nav.dashboard' },
  { id: 'mapping', label: 'Mapping', guide: 'nav.mapping' },
]
const CHAT = { id: 'chat', label: 'Assistant', guide: 'nav.chat', toggle: true }
const SETTINGS = { id: 'settings', label: 'Settings', guide: 'nav.settings' }

function RailButton({ item, active, onClick }) {
  return (
    <button
      onClick={onClick}
      data-guide={item.guide}
      title={item.label}
      aria-label={item.label}
      aria-current={active && !item.toggle ? 'page' : undefined}
      aria-pressed={item.toggle ? active : undefined}
      style={{
        width: 40, height: 40, borderRadius: 8, display: 'flex', alignItems: 'center', justifyContent: 'center',
        cursor: 'pointer', border: `1px solid ${active ? 'var(--accent-bright)' : 'transparent'}`,
        background: active ? 'color-mix(in srgb, var(--accent-bright) 18%, transparent)' : 'transparent',
        color: active ? 'var(--text-h)' : 'var(--text-dim)',
      }}
    >
      <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.7" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true">
        {ICON[item.id]}
      </svg>
    </button>
  )
}

export function Rail({ page, onPage, chatOpen, onChat }) {
  const button = (item) => <RailButton key={item.id} item={item} active={page === item.id} onClick={() => onPage(item.id)} />
  return (
    <nav
      style={{
        width: RAIL_W, flexShrink: 0, display: 'flex', flexDirection: 'column', alignItems: 'center', gap: 8,
        padding: '10px 0', borderRight: '1px solid var(--border)', background: 'var(--panel-bg)',
      }}
    >
      {TOP.map(button)}
      <span style={{ flex: 1 }} />
      <RailButton item={CHAT} active={chatOpen} onClick={onChat} />
      {button(SETTINGS)}
    </nav>
  )
}
