import { useCallback, useEffect, useRef, useState } from 'react'
import { stepsFor } from '../../../server/guideSteps.js'
import { useAssistant } from '../../hooks/useAssistant'
import { useTopicActivity } from '../../hooks/useTopicActivity'
import { snapshot } from '../../lib/robotState'
import { LOWSTATE_TOPIC, ODOM_STATUS_TOPIC } from '../../services/rosbridge'
import { ChatPanel } from './ChatPanel'
import { GuideOverlay } from './GuideOverlay'
import './assistant.css'

// The chat and its on-screen guides. It stays mounted, so the conversation outlives a page change
// and a closed panel. During a guide the panel makes way, and comes back after it.
// status: RobotMainStatus and mission: mission_executor's report, as App gets them
export function Assistant({ open, onOpen, status, statusActive, mission }) {
  const { active: lowActive, lastMsg: lowState } = useTopicActivity(LOWSTATE_TOPIC, 'unitree_go/LowState', 5000, 2000)
  const { active: odomActive, lastMsg: odom } = useTopicActivity(ODOM_STATUS_TOPIC, 'std_msgs/String', 3000)
  const live = useRef(null)
  const now = snapshot({ status, statusActive, lowState: lowActive ? lowState : null, odom: odomActive ? odom?.data : '', mission: mission?.data })
  useEffect(() => { live.current = now })
  const stateNow = useCallback(() => live.current, [])

  const [guide, setGuide] = useState(null)   // { guide, id: its message, n: a fresh start each time }
  const notes = useRef(null)
  const startGuide = useCallback((g, id) => {
    const steps = stepsFor(g, live.current)
    if (!steps.length) { notes.current(id, `Nothing to show: the robot is already past the steps of "${g.title}".`); return }
    setGuide({ guide: { ...g, steps }, id, n: Date.now() })
    onOpen(false)
  }, [onOpen])
  const chat = useAssistant({ stateNow, onGuide: startGuide })
  notes.current = chat.note
  const endGuide = (finished, step) => {
    const { guide: g, id } = guide
    chat.note(id, finished ? `The user finished the guide "${g.title}".` : `The user ended the guide "${g.title}" at step ${step} of ${g.steps.length}.`)
    setGuide(null)
    onOpen(true)
  }
  return (
    <>
      {open && <ChatPanel chat={chat} onClose={() => onOpen(false)} onGuide={startGuide} />}
      {guide && <GuideOverlay key={guide.n} guide={guide.guide} onEnd={endGuide} />}
    </>
  )
}
