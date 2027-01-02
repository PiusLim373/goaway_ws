import { useEffect, useState } from 'react'

const pad = (n) => String(n).padStart(2, '0')

// Browser time, 24 h, with the date.
export function Clock() {
  const [now, setNow] = useState(() => new Date())
  useEffect(() => {
    const t = setInterval(() => setNow(new Date()), 1000)
    return () => clearInterval(t)
  }, [])
  const date = `${now.getFullYear()}-${pad(now.getMonth() + 1)}-${pad(now.getDate())}`
  const time = `${pad(now.getHours())}:${pad(now.getMinutes())}:${pad(now.getSeconds())}`
  return (
    <span className="val-mono" style={{ display: 'flex', gap: 10, alignItems: 'baseline', fontSize: 12 }}>
      <span style={{ color: 'var(--text-dim)' }}>{date}</span>
      <span style={{ color: 'var(--text-h)', fontSize: 14, letterSpacing: 1 }}>{time}</span>
    </span>
  )
}
