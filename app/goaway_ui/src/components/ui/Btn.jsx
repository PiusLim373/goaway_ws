// Buttons with an icon, from htxgrrt_c2 (components/ui/Page.jsx)
export function Btn({ icon: Icon, children, primary, solid, small, style, ...rest }) {
  return (
    <button
      className="btn-icon"
      {...rest}
      style={{
        gap: 6, fontFamily: 'var(--font-sans)', fontSize: small ? 11 : 12, padding: small ? '3px 9px' : '6px 12px',
        borderRadius: 6, whiteSpace: 'nowrap',
        ...(primary && {
          borderColor: 'var(--accent-bright)', color: 'var(--text-h)',
          background: 'color-mix(in srgb, var(--accent-bright) 22%, transparent)',
        }),
        ...(solid && { borderColor: 'var(--accent-bright)', background: 'var(--accent-bright)', color: '#fff', fontWeight: 600 }),
        ...style,
      }}
    >
      {Icon && <Icon size={small ? 12 : 14} />}
      {children}
    </button>
  )
}

export function Spinner({ size = 10 }) {
  return (
    <span
      className="animate-spin"
      style={{ display: 'inline-block', width: size, height: size, flexShrink: 0, border: '2px solid currentColor', borderTopColor: 'transparent', borderRadius: '50%' }}
    />
  )
}
