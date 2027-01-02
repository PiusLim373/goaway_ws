// Pieces of a full page, from htxgrrt_c2 (src/c2_ui/src/components/ui/Page.jsx).

export function Page({ title, subtitle, actions, width = 1080, children, fill = false, guide }) {
  return (
    <div data-guide={guide} style={{ flex: 1, minWidth: 0, minHeight: 0, overflowY: fill ? 'hidden' : 'auto', display: 'flex', justifyContent: 'center' }}>
      <div
        style={{
          width: '100%', maxWidth: width, padding: '14px 18px 24px', display: 'flex', flexDirection: 'column', gap: 14,
          ...(fill && { minHeight: 0 }),
        }}
      >
        <header style={{ display: 'flex', alignItems: 'flex-end', gap: 12, flexWrap: 'wrap' }}>
          <div style={{ display: 'flex', flexDirection: 'column', gap: 3, flex: 1, minWidth: 220 }}>
            <h1 style={{ margin: 0, fontSize: 18, fontWeight: 600, color: 'var(--text-h)', letterSpacing: '0.01em' }}>{title}</h1>
            {subtitle && <span style={{ fontSize: 12, color: 'var(--text-dim)' }}>{subtitle}</span>}
          </div>
          {actions && <div style={{ display: 'flex', gap: 8, alignItems: 'center' }}>{actions}</div>}
        </header>
        {children}
      </div>
    </div>
  )
}

export function Card({ title, hint, actions, children, pad = 14, style }) {
  return (
    <section className="panel" style={{ borderRadius: 8, display: 'flex', flexDirection: 'column', ...style }}>
      {(title || actions) && (
        <div style={{ display: 'flex', alignItems: 'center', gap: 10, padding: '11px 14px', borderBottom: '1px solid var(--border)' }}>
          <div style={{ display: 'flex', flexDirection: 'column', gap: 2, flex: 1, minWidth: 0 }}>
            <span style={{ fontSize: 13, fontWeight: 600, color: 'var(--text-h)' }}>{title}</span>
            {hint && <span style={{ fontSize: 11.5, color: 'var(--text-dim)', lineHeight: 1.4 }}>{hint}</span>}
          </div>
          {actions}
        </div>
      )}
      <div style={{ padding: pad, display: 'flex', flexDirection: 'column', gap: 10, minHeight: 0, flex: 1 }}>{children}</div>
    </section>
  )
}

// One choice of a few, as joined buttons. options: [{ id, label, icon }]
export function Segmented({ value, options, onChange, label }) {
  return (
    <div role="radiogroup" aria-label={label} style={{ display: 'inline-flex', border: '1px solid var(--border)', borderRadius: 6, overflow: 'hidden' }}>
      {options.map((o, i) => {
        const on = o.id === value
        const Icon = o.icon
        return (
          <button
            key={o.id}
            role="radio"
            aria-checked={on}
            onClick={() => onChange(o.id)}
            style={{
              display: 'inline-flex', alignItems: 'center', gap: 6, padding: '6px 14px', fontSize: 12, cursor: 'pointer',
              border: 'none', borderLeft: i ? '1px solid var(--border)' : 'none',
              background: on ? 'color-mix(in srgb, var(--accent-bright) 24%, transparent)' : 'transparent',
              color: on ? 'var(--text-h)' : 'var(--text)', fontWeight: on ? 600 : 400,
            }}
          >
            {Icon && <Icon size={14} />}{o.label}
          </button>
        )
      })}
    </div>
  )
}
