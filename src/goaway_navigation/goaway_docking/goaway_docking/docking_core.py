"""Fixed docking without ROS: request checks, the obstacle check and the move itself."""

from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

LETHAL = 254
STOP = (0.0, 0.0, 0.0)
# Standing still: less than this much movement within SETTLE_SEC
SETTLE_SEC = 0.5
SETTLE_M = 0.01
SETTLE_RAD = math.radians(1.0)
# Measure anyway after this long: the walk may never stand perfectly still
SETTLE_MAX_SEC = 3.0
PROGRESS_M = 0.02
PROGRESS_RAD = math.radians(1.0)
JUMP_RAD = math.radians(20.0)
EPS = 1e-4


@dataclass
class Config:
    """The parameters of goaway_docking.yaml, which explains them."""

    control_rate: float = 20.0
    min_distance: float = 0.10
    max_distance: float = 2.0
    min_rotation: float = 5.0
    max_rotation: float = 45.0
    distance_tolerance: float = 0.05
    rotation_tolerance: float = 3.0
    max_corrections: int = 2
    speed_low: list = field(default_factory=lambda: [0.15, 0.15, 0.3])
    speed_mid: list = field(default_factory=lambda: [0.25, 0.20, 0.5])
    speed_high: list = field(default_factory=lambda: [0.40, 0.30, 0.7])
    min_speed: list = field(default_factory=lambda: [0.15, 0.15, 0.2])
    gain: list = field(default_factory=lambda: [1.5, 2.5, 1.5])
    decel: list = field(default_factory=lambda: [0.3, 0.3, 0.6])
    accel: list = field(default_factory=lambda: [0.3, 0.3, 1.0])
    stop_early: list = field(default_factory=lambda: [0.03, 1.0])
    turn_creep: float = 0.15
    hold_back: float = 0.1
    body: list = field(default_factory=lambda: [0.38, 0.34, 0.16])
    obstacle_timeout: float = 10.0
    clear_time: float = 0.5
    look_ahead: float = 0.6
    costmap_timeout: float = 1.5
    stall_time: float = 10.0
    timeout_factor: float = 2.0
    timeout_extra: float = 15.0
    status_timeout: float = 1.0
    odom_timeout: float = 0.5
    odom_jump: float = 0.3
    accept_states: list = field(default_factory=lambda: [
        'idle', 'canceled', 'navigation_failed', 'station', 'unlocalized'])


@dataclass
class Snapshot:
    """What the robot says about itself. Ages in s, None = never heard."""

    status_age: float
    odom_age: float
    costmap_age: float
    paused: bool
    walking: bool
    nav_state: str
    navplan_status: str
    mission_active: bool
    safety: bool


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def check_request(docking_type, x, y, yaw, speed, cfg):
    """Why this request can't be done by any robot, or None. x, y in m, yaw in deg."""
    if docking_type == 'feature':
        return 'feature docking is not available yet'
    if docking_type not in ('', 'fixed'):
        return f"unknown docking type '{docking_type}'"
    if speed not in ('', 'low', 'mid', 'high'):
        return f"unknown speed '{speed}' (low, mid or high)"
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        return 'an offset is not a number'
    if x < 0.0:
        return "offset_x is negative: it can't go backward, the LiDAR doesn't see behind"
    if x == y == yaw == 0.0:
        return 'no offset given'
    for name, v in (('offset_x', x), ('offset_y', y)):
        if v and abs(v) < cfg.min_distance - EPS:
            return f'{name} must be 0 or at least {cfg.min_distance:g} m'
    if math.hypot(x, y) > cfg.max_distance + EPS:
        return f'offset_x and offset_y together may be at most {cfg.max_distance:g} m'
    if yaw and abs(yaw) < cfg.min_rotation - EPS:
        return f'offset_yaw must be 0 or at least {cfg.min_rotation:g} deg'
    if abs(yaw) > cfg.max_rotation + EPS:
        return f'offset_yaw may be at most {cfg.max_rotation:g} deg'
    return None


def check_running(s, cfg):
    """Why the robot can't be moved (before and during a docking), or None."""
    if s.status_age is None or s.status_age > cfg.status_timeout:
        return 'no fresh robot_main_status; is goaway_quadruped_controller running?'
    if s.odom_age is None or s.odom_age > cfg.odom_timeout:
        return 'no fresh odom; is goaway_odometry running?'
    if s.paused:
        return 'the robot is paused'
    if not s.walking:
        return 'the robot is not in walking mode'
    if s.nav_state is None:
        return 'no navigation state yet; is goaway_yasmin running?'
    if s.nav_state not in cfg.accept_states:
        return f"navigation is '{s.nav_state}'"
    if s.navplan_status in ('accepted', 'executing'):
        return 'a route is unfinished'
    return None


def check_robot(s, cfg):
    """Why a docking can't start now, or None."""
    reason = check_running(s, cfg)
    if reason:
        return reason
    if s.mission_active is None:
        return 'not known yet whether a mission is open; is mission_executor running?'
    if s.mission_active:
        return 'a mission is unfinished'
    if s.safety and (s.costmap_age is None or s.costmap_age > cfg.costmap_timeout):
        return 'no fresh local costmap to see obstacles with; is nav2 running?'
    return None


class Costmap:
    """nav2's local costmap, asked whether the body touches an obstacle on its way."""

    def __init__(self, data, width, height, resolution, origin_x, origin_y, body):
        self._lethal = np.frombuffer(data, np.uint8).reshape(height, width) == LETHAL
        self._res, self._origin = resolution, (origin_x, origin_y)
        front, back, side = body
        # Points closer together than a cell, edges included
        gap = 0.8 * resolution
        xs = np.linspace(-back, front, math.ceil((front + back) / gap) + 1)
        ys = np.linspace(-side, side, math.ceil(2 * side / gap) + 1)
        self._body = np.array([(x, y) for x in xs for y in ys])

    def _cells(self, poses):
        p = np.asarray(poses, float).reshape(-1, 3)
        c, s = np.cos(p[:, 2:]), np.sin(p[:, 2:])
        x = p[:, :1] + c * self._body[:, 0] - s * self._body[:, 1]
        y = p[:, 1:2] + s * self._body[:, 0] + c * self._body[:, 1]
        col = np.floor((x - self._origin[0]) / self._res).astype(int).ravel()
        row = np.floor((y - self._origin[1]) / self._res).astype(int).ravel()
        h, w = self._lethal.shape
        on = (row >= 0) & (row < h) & (col >= 0) & (col < w)
        return row[on], col[on]

    def blocked(self, poses, now):
        """Return True when the body at one of poses covers an obstacle it isn't on already."""
        if not len(poses):
            return False
        under = np.zeros_like(self._lethal)
        under[self._cells([now])] = True
        cells = self._cells(poses)
        return bool(np.any(self._lethal[cells] & ~under[cells]))


class Move:
    """
    One docking: first to the target point with the starting heading, then the turn.

    The target is fixed in odom. update() gives the body speeds of this moment until outcome is
    'completed' or 'failed'.
    """

    def __init__(self, offsets, speed, cfg, start, t):
        x, y, yaw = offsets
        self._cfg = cfg
        self._level = {'low': cfg.speed_low, 'high': cfg.speed_high}.get(speed, cfg.speed_mid)
        c, s = math.cos(start[2]), math.sin(start[2])
        self.goal = (start[0] + x * c - y * s, start[1] + x * s + y * c,
                     wrap(start[2] + math.radians(yaw)))
        self._hold = start[2]          # heading while driving
        self._phase = None             # drive, turn or None (standing)
        self._line = (1.0, 0.0)        # way to drive, in the hold heading's frame
        self._side = 1.0               # way to turn
        self._drove, self._turned = math.hypot(x, y) < EPS, abs(yaw) < EPS
        self._may_creep = False        # once it turned
        self._corrections = 0
        self._last, self._last_t = start, t
        self._stood = deque()
        self._stand_since = None
        self._blocked_since = self._clear_since = None
        self._best, self._best_t = math.inf, t
        self._deadline = (t + cfg.timeout_extra + cfg.timeout_factor * (
            abs(x) / self._level[0] + abs(y) / self._level[1]
            + math.radians(abs(yaw)) / self._level[2]))
        self.outcome, self.message = None, ''
        self._measure(start)
        self._next(start, t)

    # -- in and out -------------------------------------------------------------------------

    def update(self, pose, t, blocked=''):
        """Body speeds (vx, vy, wz) for now. blocked: why it may not go on, '' = free."""
        if self.outcome:
            return STOP
        jumped = (math.hypot(pose[0] - self._last[0], pose[1] - self._last[1])
                  > self._cfg.odom_jump or abs(wrap(pose[2] - self._last[2])) > JUMP_RAD)
        dt, self._last, self._last_t = t - self._last_t, pose, t
        if jumped:
            return self._end('failed', 'the odometry jumped')
        self._measure(pose)
        if self._phase is None:
            self._stand(pose, t)
            return STOP
        if self._waits(t, dt, blocked):
            return STOP
        if t > self._deadline:
            return self._end('failed', 'it took too much time')
        left = self._left(pose)
        if left < self._best - (PROGRESS_M if self._phase == 'drive' else PROGRESS_RAD):
            self._best, self._best_t = left, t
        elif t - self._best_t > self._cfg.stall_time:
            return self._end('failed', f'no progress for {self._cfg.stall_time:g} s')
        early = self._cfg.stop_early
        if left <= (early[0] if self._phase == 'drive' else math.radians(early[1])):
            self._phase = None
            self._stood.clear()
            self._stand_since = t
            return STOP
        return self._drive(pose, left) if self._phase == 'drive' else self._turn(pose, left)

    def path_ahead(self, pose):
        """Poses the body goes through next, at most to the target."""
        if self._phase == 'drive':
            left = min(self._left(pose), self._cfg.look_ahead)
            n = max(0, math.ceil(left / 0.05))
            c, s = math.cos(self._hold), math.sin(self._hold)
            ux, uy = self._line
            ux, uy = ux * c - uy * s, ux * s + uy * c
            return [(pose[0] + ux * left * i / n, pose[1] + uy * left * i / n, pose[2])
                    for i in range(1, n + 1)]
        if self._phase == 'turn':
            left = max(0.0, self._left(pose))
            n = math.ceil(left / math.radians(3.0))
            return [(pose[0], pose[1], pose[2] + self._side * left * i / n)
                    for i in range(1, n + 1)]
        return []

    # -- standing ---------------------------------------------------------------------------

    def _stand(self, pose, t):
        """Wait until the robot is still, then see what is left to do."""
        self._stood.append((t, pose))
        while t - self._stood[0][0] > SETTLE_SEC:
            self._stood.popleft()
        whole = t - self._stand_since >= SETTLE_SEC
        still = all(math.hypot(p[0] - pose[0], p[1] - pose[1]) < SETTLE_M
                    and abs(wrap(p[2] - pose[2])) < SETTLE_RAD for _, p in self._stood)
        if (whole and still) or t - self._stand_since > SETTLE_MAX_SEC:
            self._next(pose, t)

    def _next(self, pose, t):
        """Pick the next phase from a standing robot, or end."""
        cfg = self._cfg
        ahead, left = self._to_goal(pose)
        too_far = cfg.turn_creep if self._may_creep else cfg.distance_tolerance
        there = (self.remaining_distance <= cfg.distance_tolerance
                 or (self._may_creep and -too_far <= ahead < 0.0
                     and abs(left) <= cfg.distance_tolerance))
        if not self._drove or not there:
            if self._drove:
                # Only the side is left to correct when it went too far
                if ahead < -too_far:
                    self._end('failed', f'it went {-ahead * 100:.0f} cm too far forward')
                    return
                if not self._correct('distance'):
                    return
            if ahead < 0.0:
                ahead = 0.0
            size = math.hypot(ahead, left) or 1.0
            self._line = (ahead / size, left / size)
            self._drove = True
            self._go('drive', t)
        elif not self._turned or self.remaining_yaw > cfg.rotation_tolerance:
            if self._turned and not self._correct('rotation'):
                return
            self._side = math.copysign(1.0, wrap(self.goal[2] - pose[2]))
            self._hold = self.goal[2]
            self._turned = self._may_creep = True
            self._go('turn', t)
        elif self.remaining_distance > cfg.distance_tolerance:
            self._end('completed', f'it crept {-ahead * 100:.0f} cm forward in the turn')
        else:
            self._end('completed', '')

    def _correct(self, what):
        if self._corrections >= self._cfg.max_corrections:
            self._end('failed', f'it stopped outside the {what} tolerance '
                                f'({self.remaining_distance * 100:.0f} cm, '
                                f'{self.remaining_yaw:.0f} deg left)')
            return False
        self._corrections += 1
        return True

    def _go(self, phase, t):
        self._phase = phase
        self._best, self._best_t = math.inf, t

    def _end(self, outcome, message):
        self.outcome, self.message, self._phase = outcome, message, None
        return STOP

    # -- moving -----------------------------------------------------------------------------

    def _waits(self, t, dt, blocked):
        """Hold for an obstacle; go on once it has been gone for a moment."""
        if blocked:
            self._blocked_since = t if self._blocked_since is None else self._blocked_since
            self._clear_since = None
            self.message = f'waiting: {blocked}'
        elif self._blocked_since is None:
            return False
        else:
            self._clear_since = t if self._clear_since is None else self._clear_since
            if t - self._clear_since >= self._cfg.clear_time:
                self._blocked_since = self._clear_since = None
                self.message = ''
                return False
        # Waiting counts for neither the time limit nor the progress
        self._deadline += dt
        self._best_t += dt
        if blocked and t - self._blocked_since >= self._cfg.obstacle_timeout:
            self._end('failed', f'{blocked} for {self._cfg.obstacle_timeout:g} s')
        return True

    def _drive(self, pose, left):
        cfg, (ux, uy) = self._cfg, self._line
        ahead, side = self._to_goal(pose)
        off_line = -ahead * uy + side * ux
        limit = self._along(self._level)
        speed = min(limit, cfg.gain[0] * left, math.sqrt(2.0 * self._along(cfg.decel) * left))
        speed = max(speed, min(limit, self._along(cfg.min_speed)))
        back = cfg.gain[1] * off_line
        vx, vy = speed * ux - back * uy, speed * uy + back * ux
        # From the hold heading's frame to the body's
        off = wrap(self._hold - pose[2])
        vx, vy = (vx * math.cos(off) - vy * math.sin(off), vx * math.sin(off) + vy * math.cos(off))
        # Backward only to undo a creep ahead of the line, never as a way to go
        vx = max(-cfg.hold_back if ahead < 0.0 else 0.0, vx)
        # Together, so the way stays straight
        scale = max(1.0, vx / self._level[0], abs(vy) / self._level[1])
        wz = max(-self._level[2], min(self._level[2], cfg.gain[2] * off))
        return (vx / scale, vy / scale, wz)

    def _turn(self, pose, left):
        """Turn, and keep to the spot: the walk creeps forward in a turn."""
        cfg = self._cfg
        dx, dy = self.goal[0] - pose[0], self.goal[1] - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        vx = max(-cfg.hold_back, min(self._level[0], cfg.gain[1] * (dx * c + dy * s)))
        vy = cfg.gain[1] * (-dx * s + dy * c)
        vy = max(-self._level[1], min(self._level[1], vy))
        speed = min(self._level[2], cfg.gain[2] * left, math.sqrt(2.0 * cfg.decel[2] * left))
        return (vx, vy, self._side * max(speed, min(self._level[2], cfg.min_speed[2])))

    def _along(self, limits):
        """Per-axis limits -> the most along the line."""
        ux, uy = abs(self._line[0]), abs(self._line[1])
        return min(limits[0] / ux if ux > EPS else math.inf,
                   limits[1] / uy if uy > EPS else math.inf)

    # -- measuring --------------------------------------------------------------------------

    def _to_goal(self, pose):
        """Ahead and to the left to the target point, seen with the hold heading."""
        dx, dy = self.goal[0] - pose[0], self.goal[1] - pose[1]
        c, s = math.cos(self._hold), math.sin(self._hold)
        return dx * c + dy * s, -dx * s + dy * c

    def _left(self, pose):
        """Way left in this phase (m or rad), negative once past."""
        if self._phase == 'drive':
            ahead, side = self._to_goal(pose)
            return ahead * self._line[0] + side * self._line[1]
        return self._side * wrap(self.goal[2] - pose[2])

    def _measure(self, pose):
        self.remaining_distance = math.hypot(self.goal[0] - pose[0], self.goal[1] - pose[1])
        self.remaining_yaw = math.degrees(abs(wrap(self.goal[2] - pose[2])))
