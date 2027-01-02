// The robot's status messages as one plain snapshot: what server/skills.js plans with, what
// stepRunner.js follows and what the assistant reads.

const OPEN_ROUTE = new Set(['accepted', 'executing'])
const OPEN_MISSION = new Set(['running', 'paused'])
const LEGS = ['FR', 'FL', 'RR', 'RL']   // motor_state[leg * 3 + joint]
const JOINTS = ['Hip', 'Thigh', 'Calf']

const parse = (text) => { try { return JSON.parse(text) } catch { return null } }

function hottest(lowState) {
  const temps = (lowState?.motor_state ?? []).slice(0, 12).map((m) => m.temperature)
  if (temps.length < 12) return null
  const max = Math.max(...temps)
  if (!max) return null   // the simulator has none
  const i = temps.indexOf(max)
  return { max, joint: `${LEGS[Math.floor(i / 3)]} ${JOINTS[i % 3]}` }
}

// Why it can't be driven or given a skill now
function blockers(s, missionOpen) {
  return [
    s.locomotion_policy === 'htx' && s.robot_mode === 'off'
      && 'HTX is not driving the motors. This is normal after goaway_ws (re)started while HTX was the active locomotion. It must be put in damping first: the ESTOP button or the damp skill. After that it can stand up.',
    !s.locomotion_policy && 'It is not known yet which locomotion is active (HTX or Unitree).',
    !s.is_paused && 'It is not paused, so navigation owns the robot: the joystick and skills need it paused.',
    missionOpen && 'A mission is unfinished: no tricks until it is completed or cancelled on the C2.',
    s.navigation_state === 'station' && 'It is held at a station: release it on the Dashboard when the task there is done.',
  ].filter(Boolean)
}

// status: RobotMainStatus. lowState: LowState. odom, mission: the JSON texts of /goaway_odometry/status
// and /mission_executor/report.
export function snapshot({ status, statusActive, lowState, odom, mission }) {
  const fresh = Boolean(statusActive && status)
  const s = fresh ? status : {}
  const missionState = parse(mission)?.state
  const missionOpen = OPEN_MISSION.has(missionState)
  return {
    fresh,
    policy: s.locomotion_policy ?? '',
    mode: s.robot_mode ?? '',
    paused: s.is_paused ?? true,
    routeOpen: OPEN_ROUTE.has(s.current_navplan_status),
    missionOpen,
    battery: s.battery_percentage || null,   // a robot that answers isn't at 0: the simulator has none
    navigation: s.navigation_state ?? '',
    localization: s.localization_status ?? '',
    mapLoaded: Boolean(s.current_map_id),
    c2: s.c2_status ?? '',
    heightScanLost: Boolean(s.height_scan_lost),
    odometry: parse(odom)?.fastlio ?? '',
    jointTemps: fresh ? hottest(lowState) : null,
    cannot: fresh ? blockers(s, missionOpen) : ["The robot's status is not coming in. Its software may be off, starting or restarting."],
  }
}
