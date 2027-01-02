import { useCallback, useEffect, useRef, useState } from 'react'
import { setQuadrupedPaused } from '../services/rosbridge'

const DOUBLE_CLICK_MS = 1000
const ERROR_MS = 5000

// The footer's PAUSE / UNPAUSE. -> { error: why the robot refused, or null, setPaused(paused) }
export function usePause() {
  const [error, setError] = useState(null)
  const last = useRef(0)
  const timer = useRef(null)
  useEffect(() => () => clearTimeout(timer.current), [])

  const setPaused = useCallback((paused) => {
    // The second click of a double click on PAUSE lands on UNPAUSE. A PAUSE always goes out.
    const since = Date.now() - last.current
    last.current = Date.now()
    if (!paused && since < DOUBLE_CLICK_MS) return
    clearTimeout(timer.current)
    setError(null)
    const fail = (why) => {
      setError(String(why?.message ?? why))
      clearTimeout(timer.current)
      timer.current = setTimeout(() => setError(null), ERROR_MS)
    }
    setQuadrupedPaused(paused, (r) => { if (!r.success) fail(r.message || 'The robot refused') }, fail)
  }, [])

  return { error, setPaused }
}
