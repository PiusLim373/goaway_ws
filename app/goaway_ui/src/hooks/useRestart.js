import { useCallback, useEffect, useRef, useState } from 'react'
import { restartTarget } from '../services/reboot'

const RESULT_MS = 5000

// A restart from the Settings page. Kept by App, so its result shows on any page.
// -> { busy: the target restarting now or null, toast: { message, tone } or null, restart(target) }
export function useRestart() {
  const [busy, setBusy] = useState(null)
  const [toast, setToast] = useState(null)
  const timer = useRef(null)
  useEffect(() => () => clearTimeout(timer.current), [])

  const restart = useCallback(async (target) => {
    clearTimeout(timer.current)
    setBusy(target)
    setToast({ message: `Restarting ${target}…`, tone: 'info' })
    const { ok, message } = await restartTarget(target)
    setToast({ message, tone: ok ? 'ok' : 'warn' })
    setBusy(null)
    timer.current = setTimeout(() => setToast(null), RESULT_MS)
  }, [])

  return { busy, toast, restart }
}
