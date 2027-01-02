// Restarts through ui_backend and the host's reboot manager: the Settings page and the assistant.

export const REBOOT_CONFIRM = {
  rosbridge: {
    title: 'Restart rosbridge',
    body: 'Live data stops for a few seconds and reconnects on its own. The robot, its '
      + 'controller, odometry and FAST_LIO keep running.',
  },
  fastlio: {
    title: 'Restart FAST_LIO',
    body: 'FAST_LIO and its LiDAR merger restart with a fresh map. Odometry keeps going on the '
      + 'legs and links the new FAST_LIO in a few seconds without a jump, but keeps any error '
      + 'it already had. Only while the robot stands or lies still: FAST_LIO calibrates its '
      + 'IMU when it starts.',
  },
  goaway_ws: {
    title: 'Restart the ROS stack',
    body: 'Every node in goaway_run stops and relaunches: the HTX controller, odometry, '
      + 'FAST_LIO, the height map and rosbridge. Live data drops for about a minute. Lie the '
      + 'robot down first: the restart is refused while HTX holds it up (anything but '
      + 'Damping or Off).',
  },
}

// The reboot manager waits for the restarted service itself before reporting done, so this
// only has to outlast its own budget (120 s container + 30 s rosbridge) plus a little slack.
const POLL_INTERVAL_MS = 1500
const POLL_TIMEOUT_MS = 180000

// target: a key of REBOOT_CONFIRM -> { ok, message }, once the restart is over
export async function restartTarget(target) {
  try {
    const res = await fetch(`/api/system/reboot/${target}`, { method: 'POST' })
    if (!res.ok) {
      const { error } = await res.json().catch(() => ({}))
      throw new Error(error || `reboot request failed (${res.status})`)
    }
    const deadline = Date.now() + POLL_TIMEOUT_MS
    for (;;) {
      await new Promise((r) => setTimeout(r, POLL_INTERVAL_MS))
      // A dropped poll isn't a failed reboot (the manager and this backend aren't
      // restarted); the deadline ends a genuinely stuck one.
      const job = await fetch('/api/system/status')
        .then((r) => (r.ok ? r.json() : null))
        .then((s) => s?.job)
        .catch(() => null)
      if (job && job.target === target && job.state !== 'running') return { ok: job.state === 'done', message: job.message }
      if (Date.now() > deadline) return { ok: false, message: `${target} restart timed out — check the robot.` }
    }
  } catch (err) {
    console.error(`[reboot] ${target} failed:`, err)
    return { ok: false, message: err.message }
  }
}
