import math

from goaway_docking.docking_core import (check_request, check_robot, Config, Costmap, Move,
                                         Snapshot, wrap)
import numpy as np
import pytest

CFG = Config()
DT = 1.0 / CFG.control_rate
START = (3.0, -2.0, 0.7)


class Robot:
    """
    A walking robot behind nav2's smoother: slow to react, weak sideways, can sway.

    Like the HTX walk it stands still for very slow commands, and creeps forward in a turn and when
    it walks sideways.
    """

    def __init__(self, pose, sway=0.0, side=0.8, stuck=False, rolls=True,
                 creep=(0.0, 0.0), side_creep=0.0):
        self.pose, self.sway, self.side, self.stuck = pose, sway, side, stuck
        self.rolls, self.creep = rolls, creep   # creep: m forward and left per rad turned
        self.side_creep = side_creep            # m forward per m sideways
        self.cmd, self.vel = [0.0] * 3, [0.0] * 3
        self.sent = []
        self.start, self.least_ahead = pose, 0.0

    def step(self, speeds):
        self.sent.append(speeds)
        for i, (up, down) in enumerate(((0.3, 1.0), (0.3, 1.0), (1.0, 1.0))):
            rate = up if abs(speeds[i]) > abs(self.cmd[i]) else down
            self.cmd[i] += max(-rate * DT, min(rate * DT, speeds[i] - self.cmd[i]))
        out = [0.0 if abs(c) < 0.05 else c for c in self.cmd]
        if math.hypot(out[0], out[1]) + abs(out[2]) <= 0.1:
            out = [0.0] * 3
        for i in range(3):
            self.vel[i] += (out[i] - self.vel[i]) * DT / 0.15
        if not self.rolls and speeds == (0.0, 0.0, 0.0):
            self.cmd, self.vel = [0.0] * 3, [0.0] * 3
        if self.stuck:
            return
        x, y, yaw = self.pose
        vx, vy = self.vel[0], self.vel[1] * self.side + self.sway * self.vel[0]
        vx, vy = (v + c * abs(self.vel[2]) for v, c in zip((vx, vy), self.creep))
        vx += self.side_creep * abs(self.vel[1])
        self.pose = (x + (vx * math.cos(yaw) - vy * math.sin(yaw)) * DT,
                     y + (vx * math.sin(yaw) + vy * math.cos(yaw)) * DT,
                     wrap(yaw + self.vel[2] * DT))
        ahead = ((self.pose[0] - self.start[0]) * math.cos(self.start[2])
                 + (self.pose[1] - self.start[1]) * math.sin(self.start[2]))
        self.least_ahead = min(self.least_ahead, ahead)


def target(start, x, y, yaw):
    return (start[0] + x * math.cos(start[2]) - y * math.sin(start[2]),
            start[1] + x * math.sin(start[2]) + y * math.cos(start[2]),
            wrap(start[2] + math.radians(yaw)))


def run(offsets, start=START, speed='mid', blocked=lambda t: '', cfg=CFG, limit=120.0, **robot):
    bot = Robot(start, **robot)
    move = Move(offsets, speed, cfg, start, 0.0)
    t = 0.0
    while move.outcome is None and t < limit:
        bot.step(move.update(bot.pose, t, blocked(t)))
        t += DT
    return move, bot, t


def assert_arrived(move, bot, start, offsets):
    assert move.outcome == 'completed', move.message
    goal = target(start, *offsets)
    assert math.hypot(bot.pose[0] - goal[0], bot.pose[1] - goal[1]) <= CFG.distance_tolerance
    assert abs(wrap(bot.pose[2] - goal[2])) <= math.radians(CFG.rotation_tolerance)


@pytest.mark.parametrize('speed', ['low', 'mid', 'high'])
@pytest.mark.parametrize('offsets', [
    (0.1, 0, 0), (2.0, 0, 0), (0, 0.1, 0), (0, -2.0, 0), (0, 0, 5), (0, 0, 45), (0, 0, -45),
    (0.2, 0.1, 0), (1.0, -0.5, 30), (0.5, 1.5, -45)])
def test_arrives(offsets, speed):
    move, bot, _ = run(offsets, speed=speed)
    assert_arrived(move, bot, START, offsets)
    assert bot.sent[-1] == (0.0, 0.0, 0.0)


@pytest.mark.parametrize('offsets', [(0, 1.5, -45), (0, -1.5, 45), (0.1, 1.0, -45), (2.0, 0, 0)])
def test_never_walks_backward_without_hold_back(offsets):
    _, bot, _ = run(offsets, cfg=Config(hold_back=0.0), sway=0.15)
    assert min(s[0] for s in bot.sent) >= 0.0


@pytest.mark.parametrize('yaw', [45, -45])
def test_turns_across_half_circle(yaw):
    start = (0.0, 0.0, math.copysign(math.pi - 0.2, yaw))
    move, bot, t = run((0, 0, yaw), start=start)
    assert_arrived(move, bot, start, (0, 0, yaw))
    assert t < 10.0


def test_speed_stays_within_the_level():
    for speed, level in (('low', CFG.speed_low), ('high', CFG.speed_high)):
        _, bot, _ = run((1.2, 1.2, 45), speed=speed, sway=0.1)
        for i in range(3):
            assert max(abs(s[i]) for s in bot.sent) <= level[i] + 1e-9


@pytest.mark.parametrize('sway', [0.2, -0.2])
def test_steers_back_when_it_sways(sway):
    move, bot, _ = run((2.0, 0, 0), sway=sway)
    assert_arrived(move, bot, START, (2.0, 0, 0))


def test_remaining_counts_down():
    move = Move((1.0, 0, 30), 'mid', CFG, START, 0.0)
    assert move.remaining_distance == pytest.approx(1.0)
    assert move.remaining_yaw == pytest.approx(30.0)
    move, _, _ = run((1.0, 0, 30))
    assert move.remaining_distance <= CFG.distance_tolerance


def test_obstacle_waits_then_goes_on():
    move, bot, _ = run((1.0, 0, 0), blocked=lambda t: 'obstacle ahead' if 2 < t < 8 else '')
    assert_arrived(move, bot, START, (1.0, 0, 0))
    waiting = bot.sent[int(2 / DT) + 2:int(8 / DT)]
    assert all(s == (0.0, 0.0, 0.0) for s in waiting)


def test_obstacle_that_stays_fails():
    move, bot, t = run((1.0, 0, 0), blocked=lambda t: 'obstacle ahead' if t > 2 else '')
    assert move.outcome == 'failed' and 'obstacle ahead' in move.message
    assert t == pytest.approx(2 + CFG.obstacle_timeout, abs=0.3)
    assert bot.sent[-1] == (0.0, 0.0, 0.0)


@pytest.mark.parametrize('shift', [0.0, 0.05, 0.1, 0.15])
def test_waiting_counts_for_no_limit(shift):
    # Three waits, each shorter than obstacle_timeout, with little time between them. Rolling on
    # after the stop, or an unlucky moment to stop, counts as progress and would hide a stall timer
    # that keeps running
    cfg = Config(timeout_extra=3.0, stall_time=3.0)
    move, _, _ = run((1.0, 0, 0), cfg=cfg, rolls=False,
                     blocked=lambda t: 'x' if (t + shift) % 11 > 2 and t < 32 else '')
    assert move.outcome == 'completed', move.message


def test_flickering_obstacle_does_not_stutter():
    move, bot, _ = run((1.0, 0, 0), blocked=lambda t: 'x' if 2 < t < 4 and int(t * 5) % 2 else '')
    assert move.outcome == 'completed'
    starts = sum(1 for a, b in zip(bot.sent, bot.sent[1:])
                 if a == (0.0, 0.0, 0.0) and b != a)
    assert starts <= 2


def test_stuck_fails():
    move, _, t = run((1.0, 0, 0), stuck=True)
    assert move.outcome == 'failed' and 'progress' in move.message
    assert t == pytest.approx(CFG.stall_time, abs=0.5)


def test_too_slow_overall_fails():
    cfg = Config(timeout_factor=0.5, timeout_extra=1.0)
    move, _, _ = run((2.0, 0, 0), cfg=cfg)
    assert move.outcome == 'failed' and 'time' in move.message


def test_odom_jump_fails():
    move = Move((1.0, 0, 0), 'mid', CFG, (0, 0, 0), 0.0)
    move.update((0, 0, 0), 0.0, '')
    assert move.update((0.5, 0, 0), 0.05, '') == (0.0, 0.0, 0.0)
    assert move.outcome == 'failed' and 'jump' in move.message


def test_too_far_forward_fails():
    move = Move((0.5, 0, 0), 'mid', CFG, (0, 0, 0), 0.0)
    x, t = 0.0, 0.0
    while move.outcome is None and t < 60:
        move.update((x, 0, 0), t, '')
        x, t = min(x + 0.02, 0.62), t + DT
    assert move.outcome == 'failed' and 'too far' in move.message


@pytest.mark.parametrize('yaw', [45, -45, 20])
def test_creeps_forward_while_turning(yaw):
    move, bot, _ = run((0, 0, yaw), cfg=Config(hold_back=0.0), creep=(0.13, 0.05))
    assert move.outcome == 'completed', move.message
    assert min(s[0] for s in bot.sent) >= 0.0
    ahead = ((bot.pose[0] - START[0]) * math.cos(bot.pose[2])
             + (bot.pose[1] - START[1]) * math.sin(bot.pose[2]))
    side = (-(bot.pose[0] - START[0]) * math.sin(bot.pose[2])
            + (bot.pose[1] - START[1]) * math.cos(bot.pose[2]))
    assert 0.02 < ahead < 0.13 and abs(side) <= CFG.distance_tolerance
    assert ('crept' in move.message) == (move.remaining_distance > CFG.distance_tolerance)


def test_creeps_too_far_while_turning():
    move, _, _ = run((0, 0, 45), cfg=Config(hold_back=0.0), creep=(0.4, 0))
    assert move.outcome == 'failed' and 'too far' in move.message


@pytest.mark.parametrize('yaw', [45, -45])
def test_may_back_up_against_the_creep(yaw):
    move, bot, _ = run((0, 0, yaw), creep=(0.13, 0.05))
    assert_arrived(move, bot, START, (0, 0, yaw))
    assert -0.1 - 1e-9 <= min(s[0] for s in bot.sent) < 0.0


@pytest.mark.parametrize('y', [2.0, -2.0, 0.5])
def test_may_back_up_against_the_creep_sideways(y):
    move, bot, _ = run((0, y, 0), side_creep=0.15)
    assert_arrived(move, bot, START, (0, y, 0))
    assert -0.1 - 1e-9 <= min(s[0] for s in bot.sent) < 0.0
    assert bot.least_ahead > -0.01


def test_creeps_too_far_sideways():
    move, bot, _ = run((0, 2.0, 0), cfg=Config(hold_back=0.0), side_creep=0.15)
    assert move.outcome == 'failed' and 'too far' in move.message
    assert min(s[0] for s in bot.sent) >= 0.0


def test_backs_up_only_when_ahead():
    _, bot, _ = run((1.0, 0.5, 0), sway=0.2)
    assert min(s[0] for s in bot.sent) >= 0.0


def test_corrections_run_out():
    # Always ends up beside the target
    move = Move((0.5, 0, 0), 'mid', CFG, (0, 0, 0), 0.0)
    x, t = 0.0, 0.0
    while move.outcome is None and t < 200:
        move.update((x, 0.1, 0), t, '')
        x, t = min(x + 0.01, 0.49), t + DT
    assert move.outcome == 'failed'


# -- requests ------------------------------------------------------------------------------


def ask(x=0.0, y=0.0, yaw=0.0, kind='', speed=''):
    return check_request(kind, x, y, yaw, speed, CFG)


def test_good_requests():
    for ok in (ask(0.1), ask(2.0), ask(0, -0.5), ask(0, 0, -45.0), ask(1, 1, 5), ask(0, 2.0),
               ask(0.5, kind='fixed', speed='high'), ask(float(np.float32(0.1)))):
        assert ok is None


@pytest.mark.parametrize('request_, why', [
    (ask(-0.5), 'backward'), (ask(), 'offset'),
    (ask(0.05), 'at least'), (ask(1, 0.05), 'at least'),
    (ask(1.5, 1.5), 'at most'), (ask(0, 0, 4), 'at least'), (ask(0, 0, -46), 'at most'),
    (ask(math.nan), 'number'), (ask(0, math.inf), 'number'),
    (ask(1, kind='feature'), 'not available'), (ask(1, kind='magic'), 'type'),
    (ask(1, speed='warp'), 'speed')])
def test_refused_requests(request_, why):
    assert request_ is not None and why in request_


def robot(**changes):
    good = {'status_age': 0.1, 'odom_age': 0.01, 'costmap_age': 0.3, 'paused': False,
            'walking': True, 'nav_state': 'idle', 'navplan_status': 'completed',
            'mission_active': False, 'safety': True}
    return check_robot(Snapshot(**{**good, **changes}), CFG)


def test_robot_ready():
    assert robot() is None
    for state in ('canceled', 'navigation_failed', 'station', 'unlocalized'):
        assert robot(nav_state=state) is None
    assert robot(costmap_age=None, safety=False) is None


@pytest.mark.parametrize('changes, why', [
    ({'status_age': None}, 'robot_main_status'), ({'status_age': 2.0}, 'robot_main_status'),
    ({'odom_age': None}, 'odom'), ({'odom_age': 1.0}, 'odom'),
    ({'costmap_age': None}, 'costmap'), ({'costmap_age': 5.0}, 'costmap'),
    ({'paused': True}, 'paused'), ({'walking': False}, 'walking'),
    ({'nav_state': None}, 'navigation'), ({'nav_state': 'navigating'}, 'navigating'),
    ({'nav_state': 'waiting'}, 'waiting'), ({'nav_state': 'map_switching'}, 'map_switching'),
    ({'navplan_status': 'accepted'}, 'route'), ({'navplan_status': 'executing'}, 'route'),
    ({'mission_active': True}, 'mission'), ({'mission_active': None}, 'mission')])
def test_robot_not_ready(changes, why):
    assert why in robot(**changes)


# -- obstacles -----------------------------------------------------------------------------


def costmap(*obstacles, size=100, res=0.05, origin=(-2.5, -2.5)):
    grid = np.zeros((size, size), np.uint8)
    for x, y in obstacles:
        grid[int((y - origin[1]) / res), int((x - origin[0]) / res)] = 254
    return Costmap(grid.tobytes(), size, size, res, *origin, CFG.body)


def blocked(offsets, *obstacles, pose=(0.0, 0.0, 0.0)):
    move = Move(offsets, 'mid', CFG, pose, 0.0)
    move.update(pose, 0.0, '')
    return costmap(*obstacles).blocked(move.path_ahead(pose), pose)


def test_obstacle_on_the_way_blocks():
    assert blocked((1, 0, 0), (0.6, 0.0))
    assert blocked((1, 0, 0), (0.6, 0.14))
    assert blocked((0, 1, 0), (0.0, 0.5))
    assert blocked((0, -1, 0), (0.2, -0.5))
    assert blocked((0, 0, 45), (0.3, 0.27))


def test_obstacle_elsewhere_does_not():
    assert not blocked((1, 0, 0))
    assert not blocked((1, 0, 0), (0.6, 0.3), (-0.6, 0.0))      # beside, behind
    assert not blocked((0.1, 0, 0), (0.6, 0.0))                 # past the target
    assert not blocked((0, 0, -45), (0.3, 0.27))                # the other way round
    assert not blocked((1, 0, 0), (0.2, 0.0))                   # already under the robot
    assert not blocked((1, 0, 0), pose=(50.0, 0.0, 0.0))        # off the map


def test_obstacle_with_a_turned_robot():
    assert blocked((1, 0, 0), (0.0, 0.6), pose=(0.0, 0.0, math.pi / 2))
    assert not blocked((1, 0, 0), (0.6, 0.0), pose=(0.0, 0.0, math.pi / 2))
