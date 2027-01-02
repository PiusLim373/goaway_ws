// The steps of an on-screen guide (goaway_llm/guides.json) that are left in the robot's state.
// Used by the server and the page. only_in, skip_in: modes, or one of the words below.
const UPRIGHT = new Set(['upright_walk', 'shake_hand_left', 'shake_hand_right', 'wave_left', 'wave_right'])
const wordsOf = (s) => (s?.fresh ? [
  s.mode, s.policy, s.paused ? 'paused' : 'unpaused',
  UPRIGHT.has(s.mode) && 'upright', ['lie_down', 'damping', 'off'].includes(s.mode) && 'ground',
] : [])

// Empty when there is nothing left to do but opening the page
export function stepsFor(guide, state) {
  const now = new Set(wordsOf(state))
  const left = guide.steps.filter((s) => (!s.only_in || s.only_in.some((w) => now.has(w))) && !s.skip_in?.some((w) => now.has(w)))
  return left.some((s) => !s.nav) ? left : []
}
