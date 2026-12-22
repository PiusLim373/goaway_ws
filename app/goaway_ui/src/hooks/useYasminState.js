import { useEffect, useState } from 'react'
import { subscribe } from '../services/rosbridge'

// goaway_yasmin's own state (latched). robot_main_status shows `paused` over it while the
// robot is paused, so a paused robot at a station only shows `station` here.
export function useYasminState() {
  const [state, setState] = useState('')
  useEffect(() => subscribe('/yasmin_state', 'std_msgs/msg/String', (msg) => setState(msg.data)), [])
  return state
}
