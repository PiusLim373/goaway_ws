"""
The mission executor: runs one mission's skills on the robot, connected to C2 or not.

C2 sends the whole mission (command 'start'). Local skills are done here. A Go to waypoint asks C2
for its route (`want` in the report) and is over when the last part of that route completes. After
every change the whole state is saved and reported until C2 confirms it (ack).

tick() moves everything on and never blocks. Skills are generators: each yield waits for the next
tick. The robot's and the link's methods return futures; see FakeRobot and FakeLink in the tests
for what they have to offer.
"""

from concurrent.futures import Future
import copy
import logging
import os
import shutil
import threading

from mission_core import flow
from mission_core.clock import Clock

log = logging.getLogger('mission_core')

LIVE = ('running', 'paused')
DRIVING = ('accepted', 'executing')
RESEND_SEC = 5.0
UPLOAD_RETRY_SEC = (5.0, 60.0)
STOP_EVERY_SEC = 1.0
STOP_WARN_SEC = 15.0
VA_RETRY_SEC = 5.0
UNPAUSE_WAIT_SEC = 3.0
EVENTS_KEPT = 500
SEEN_KEPT = 100
WHY_LEN = 200
SEQ_JUMP = 1000      # past anything C2 may have heard that this disk has lost
ANOMALY = {'intrusion': 'Intrusion', 'fire': 'Fire'}
MISSING = {'va': 'video analytics', 'sound': 'sound'}
RESTARTED = "The robot's software restarted"
PAUSED = 'The robot is paused: unpause it to carry on'
NO_LINK = 'No connection to C2: waiting for a route'
SOUND_OFF = {'on': False}
HERE = object()       # an event of the current skill
REPORT_KEYS = ('mission_id', 'seq', 'state', 'at', 'laps', 'steps', 'done', 'want', 'need',
               'message', 'waiting', 'until', 'va', 'sound', 'alarm', 'held', 'shots',
               'anomalies')


def _done(ok, message):
    f = Future()
    f.set_result((ok, message))
    return f


def _because(text, args):
    """Add the reason an operator gave, if any."""
    why = str(args.get('why') or '').strip()[:WHY_LEN]
    return f'{text}: {why}' if why else text


def _new_mission(mid, label, blocks):
    return {'mission_id': mid, 'label': label, 'blocks': blocks, 'state': 'running', 'at': None,
            'laps': {}, 'lapped': {}, 'steps': {}, 'done': 0, 'tried': 0, 'visit': 0,
            'want': None, 'leg': None, 'over': None, 'need': None, 'message': '', 'waiting': '',
            'until': None, 'va': None, 'sound': None, 'alarm': False, 'held': False,
            'quiet': False, 'events': [], 'n': 0, 'shots': [], 'shot_n': 0, 'anomalies': [],
            'uploads': [], 'seen': [], 'seq': 0, 'acked': 0, 'clock': '', 'offset': 0.0}


def _wait(future):
    """Wait for a future inside a skill; one that breaks counts as failed."""
    while not future.done():
        yield
    try:
        return future.result()
    except Exception as exc:  # noqa: B902  whatever the robot's code raised
        return False, str(exc) or type(exc).__name__, 0


class MissionExecutor:

    def __init__(self, robot, link, store, skills=(), clock=None):
        self._robot = robot
        self._link = link
        self._store = store
        self._skills = tuple(skills)
        self._clock = clock or Clock()
        self._lock = threading.RLock()
        self._all = {}          # mission_id -> mission C2 has not fully heard about yet
        self._m = None          # the current one; an ended one until the next starts
        self._main = None       # the skill being done
        self._side = []         # anomaly lanes, switching things off, answering commands
        self._off = []          # switching off after an ended mission; the next one waits
        self._epoch = 0         # moves on when the mission is stopped, resumed or ended
        self._resuming = False
        self._dirty = set()
        self._sent = {}         # mission_id -> (seq, when)
        self._was_online = False
        self._stopping = None
        self._stop_at = self._stop_since = None
        self._stop_told = False
        self._va_at = None
        self._upload = None     # (mission_id, key, future)
        self._upload_at = 0.0
        self._upload_gap = UPLOAD_RETRY_SEC[0]
        self._load()

    def _load(self):
        for saved in self._store.load():
            m = self._revive(saved)
            if m is None:
                continue
            self._all[m['mission_id']] = m
            if m['state'] in LIVE:
                self._m = m
            elif m['alarm'] or (m['state'] != 'completed' and (m['va'] or m['sound'])):
                self._off.append(self._all_off(m))
        m = self._m
        if m is None:
            return
        # Loops stopped with the old process; never drive off by itself after a reboot
        m['quiet'] = True
        if m['state'] == 'running':
            self._need('restart', RESTARTED)
        self._flush()

    def _revive(self, saved):
        """Bring back a mission from the disk, maybe an older version's; None: it is no use."""
        m = {**_new_mission(saved['mission_id'], '', []), **saved}
        try:
            if m['state'] in LIVE:
                flow.find(m['blocks'], m['at'])['p']
            m['seq'] += SEQ_JUMP
            m['n'] += SEQ_JUMP
            if m['clock'].startswith(self._clock.boot + '_'):
                self._shift(m, m['clock'], self._clock.offset - m['offset'])
            m.update(clock=self._clock.tag, offset=self._clock.offset)
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            log.error('mission %s set aside: %r', saved['mission_id'], exc)
            self._store.set_aside(saved['mission_id'])
            return None
        self._dirty.add(m['mission_id'])
        return m

    # -- clocks ------------------------------------------------------------------------------

    def _stamp(self):
        return {'at': self._clock.now(), 'clock': self._clock.tag}

    def _shift(self, m, tag, moved):
        """Move along what was noted before the clock was set."""
        for x in (*m['events'], *m['shots'], *m['anomalies'], *m['uploads'], m['need']):
            if x and x.get('clock') == tag:
                x.update(at=x['at'] + moved, clock=self._clock.tag)
        if m['until'] is not None:
            m['until'] += moved

    def _follow_clock(self):
        tag, moved = self._clock.tag, self._clock.step()
        if not moved:
            return
        log.warning('the clock was set by %.0f s', moved)
        for mid, m in self._all.items():
            self._shift(m, tag, moved)
            m.update(clock=self._clock.tag, offset=self._clock.offset)
            self._dirty.add(mid)

    # -- from C2 ---------------------------------------------------------------------------

    def command(self, op, args):
        """Do one of start, have, pause, resume, cancel, leg, leg_over: Future of (ok, message)."""
        handler = {'start': self._start, 'have': self._have, 'pause': self._pause,
                   'resume': self._resume, 'cancel': self._cancel, 'leg': self._leg,
                   'leg_over': self._leg_over}.get(op)
        if handler is None or not isinstance(args, dict):
            return _done(False, f'unknown mission command {op!r}')
        with self._lock:
            try:
                return handler(args)
            except (KeyError, TypeError, ValueError, AttributeError, OSError) as exc:
                return _done(False, f'bad {op} command: {exc!r}')
            finally:
                self._flush()

    def _live(self, args):
        m = self._m
        if m is None or m['state'] not in LIVE or m['mission_id'] != args['mission_id']:
            return None
        return m

    def _has(self, mid):
        return mid in self._all or (self._m is not None and self._m['mission_id'] == mid)

    def _have(self, args):
        return _done(True, 'yes') if self._has(args['mission_id']) else \
            _done(False, 'the robot does not have that mission')

    def _start(self, args):
        mid, label, blocks = args['mission_id'], str(args['label']), args['blocks']
        if self._has(mid):
            return _done(True, 'already has it')
        cur = self._m
        if cur is not None and cur['state'] in LIVE:
            return _done(False, f'the robot is on mission {cur["label"]}')
        if self._leg_driving():
            return _done(False, 'the robot is still stopping the last route')
        for b in flow.walk(blocks):
            if b['type'] not in flow.SKILL_NAME or not isinstance(b['p'], dict):
                raise ValueError(f'unknown skill {b["type"]}')
        self._store.folder(mid)
        m = _new_mission(mid, label, blocks)
        m.update(clock=self._clock.tag, offset=self._clock.offset)
        self._all[mid] = self._m = m
        self._epoch += 1
        self._stop_since, self._stop_told = None, False
        self._event('Mission received')
        self._goto_step(flow.first(blocks, m['laps']))
        return _done(True, 'started')

    def _pause(self, args):
        m = self._live(args)
        if m is None:
            return _done(False, 'the robot is not on that mission')
        if m['state'] == 'paused':
            return _done(True, 'already paused')
        if args.get('visit') not in (None, (m['want'] or {}).get('visit')):
            return _done(True, 'the mission has moved on')
        self._epoch += 1
        self._main = None
        m['steps'][m['at']] = 'waiting'
        text = str(args.get('why') or 'Paused by the operator')
        m.update(state='paused', held=True, want=None, need=None, waiting='', until=None,
                 message=text)
        self._event(text)
        out = Future()

        def hold():
            ok, message, *_ = yield from _wait(self._robot.pause(True))
            self._event('The robot is paused' if ok else
                        f'The robot did not pause: {message}', 'info' if ok else 'error', m=m)
            out.set_result((True, 'paused' if ok else f'stopped, but it did not pause: {message}'))
        self._side.append(hold())
        return out

    def _resume(self, args):
        m = self._live(args)
        if m is None:
            return _done(False, 'the robot is not on that mission')
        if m['state'] != 'paused':
            return _done(True, 'already running')
        if self._resuming:
            return _done(False, 'already resuming')
        if self._leg_driving():
            return _done(False, 'the robot is still stopping')
        self._resuming = True
        out = Future()
        self._side.append(self._do_resume(m, args, out))
        return out

    def _do_resume(self, m, args, out):
        try:
            if m['held']:
                ok, message, *_ = yield from _wait(self._robot.pause(False))
                if not ok:
                    out.set_result((False, f"can't be unpaused: {message}"))
                    return
                end = self._clock.mono() + UNPAUSE_WAIT_SEC
                while self._robot.nav()['paused'] and self._clock.mono() < end:
                    yield
        finally:
            self._resuming = False
        if m['state'] != 'paused':
            out.set_result((False, 'the mission has ended'))
            return
        need, skip = m['need'], bool(args.get('skip'))
        asked = bool(need) and need['kind'] == 'ask'
        also = [need['va']] if need and need.get('va') else []
        self._epoch += 1
        m['held'] = False
        if m['alarm'] or (m['quiet'] and m['sound']):
            m['alarm'] = False
            self._side.append(_wait(self._play(m['sound'] or SOUND_OFF)))
        m['quiet'] = False
        block = flow.find(m['blocks'], m['at'])
        if asked or skip:
            self._event(_because('Continued by the operator' if asked else
                                 f'{flow.step_name(block)} skipped by the operator', args),
                        also=also)
            self._goto_step(self._advance('done' if asked else 'skipped'))
        else:
            self._event(_because('Retried by the operator', args) if need else
                        f'Resumed: {flow.step_name(block)}', also=also)
            self._goto_step(block)
        out.set_result((True, 'resumed'))

    def _cancel(self, args):
        m = self._live(args)
        if m is None:
            return _done(True, 'not on that mission')
        if m['held']:
            self._event('The robot stays paused', block=None)
        self._finish('cancelled', str(args.get('why') or 'Cancelled'))
        return _done(True, 'cancelled')

    def _leg(self, args):
        """Take note of a route part about to be driven; False: it must not be."""
        m = self._live(args)
        want = m['want'] if m else None
        if want is None or m['state'] != 'running' or want['visit'] != args['visit']:
            return _done(False, 'the mission no longer wants this route')
        m['leg'] = {'navplan_id': int(args['navplan_id']), 'last': bool(args['last'])}
        self._dirty.add(m['mission_id'])
        return _done(True, 'ok')

    def _leg_over(self, args):
        """C2's word on the wanted Go to: already there, or no way to get there."""
        m = self._live(args)
        if m and m['want'] and m['want']['visit'] == args['visit']:
            m['over'] = {'ok': bool(args['ok']), 'message': str(args.get('message') or '')}
            self._dirty.add(m['mission_id'])
        return _done(True, 'ok')

    def ack(self, mission_id, seq):
        """C2 has saved everything up to report `seq`."""
        with self._lock:
            m = self._all.get(mission_id)
            if m is None or not isinstance(seq, int) or seq <= m['acked']:
                return
            m['acked'] = min(seq, m['seq'])
            m['events'] = [e for e in m['events'] if e['seq'] > seq]
            self._dirty.add(mission_id)

    # -- time ---------------------------------------------------------------------------------

    def tick(self):
        """Move everything on; call about 5 times a second."""
        with self._lock:
            self._follow_clock()
            for work in (self._off, self._side):
                for g in list(work):      # a step may add more
                    if not self._step(g):
                        work.remove(g)
            main = None if self._off else self._main
            if main is not None and not self._step(main) and self._main is main:
                self._main = None
            self._guard_stop()
            self._guard_va()
            self._uploads()
            self._flush()
            self._reports()
            self._forget()

    def _step(self, gen):
        """Run a generator to its next yield; False when it is over."""
        try:
            next(gen)
            return True
        except StopIteration:
            return False
        except Exception:  # noqa: B902  a bug must not take the other work down
            log.exception('mission step failed')
            if gen is self._main:
                self._need('failed', 'The robot could not do this skill (see its log)')
            return False

    def _leg_driving(self):
        leg = self._m and self._m['leg']
        nav = self._robot.nav()
        return bool(leg) and nav['navplan_id'] == leg['navplan_id'] and nav['status'] in DRIVING

    def _guard_stop(self):
        """Stop a route of this mission that is driven while the mission doesn't run."""
        if self._stopping is not None:
            if not self._stopping.done():
                return
            self._stopping = None
        m, now = self._m, self._clock.mono()
        if m is None or m['state'] == 'running' or not self._leg_driving():
            self._stop_at = self._stop_since = None
            self._stop_told = False
            return
        self._stop_since = self._stop_since or now
        if now - self._stop_since > STOP_WARN_SEC and not self._stop_told:
            self._stop_told = True
            self._event('The robot does not stop', 'error')
        if self._stop_at is None or now - self._stop_at >= STOP_EVERY_SEC:
            self._stop_at = now
            self._stopping = self._robot.stop()

    def _guard_va(self):
        """Turn analytics on again when whatever does it was restarted."""
        m, now = self._m, self._clock.mono()
        if m is None or m['state'] not in LIVE or not m['va'] or self._robot.va_on() is not False:
            return
        if self._va_at is not None and now - self._va_at < VA_RETRY_SEC:
            return
        self._va_at = now
        self._robot.va(True, flow.find(m['blocks'], m['va'])['p']['detect'])

    # -- walking the flow -----------------------------------------------------------------------

    def _goto_step(self, block):
        """Make `block` the current skill; None: the flow is done."""
        m = self._m
        if block is None:
            self._finish('completed', 'Completed')
            return
        self._enter(block)
        m.update(state='running', need=None, message='')
        self._main = self._work(m)

    def _enter(self, block):
        m = self._m
        m.update(at=block['id'], tried=0, want=None, over=None)
        m['steps'][block['id']] = 'running'
        self._changed()
        for b in flow.path_to(m['blocks'], block['id']):
            laps = flow.laps_of(m['blocks'], b['id'], m['laps'])
            if b['type'] == 'repeat' and m['lapped'].get(b['id']) != laps:
                m['lapped'][b['id']] = laps
                self._event(f'Lap {laps[-1]} of {b["p"]["times"]}', block=b['id'])

    def _advance(self, how):
        """Close the current skill ('done' or 'skipped') and find the next."""
        m = self._m
        m['steps'][m['at']] = how
        m['done'] += 1
        block, relapped = flow.after(m['blocks'], m['at'], m['laps'])
        for rid in relapped:
            for b in flow.walk(flow.find(m['blocks'], rid)['blocks']):
                m['steps'].pop(b['id'], None)
        return block

    def _work(self, m):
        while True:
            block = flow.find(m['blocks'], m['at'])
            how, message = yield from self._do(m, block)
            if how == 'stopped':
                return
            m.update(waiting='', until=None, want=None, over=None)
            if how == 'failed':
                if not self._after_failure(m, block, message):
                    return
                if m['steps'][block['id']] == 'running':
                    yield
                    continue
            block = self._advance('done' if how == 'done' else 'skipped')
            if block is None:
                self._finish('completed', 'Completed')
                return
            self._enter(block)
            yield

    def _after_failure(self, m, block, message):
        """Apply the skill's Failure outcome. True: go on (retry or skip)."""
        on_fail = block['p'].get('on_fail', 'intervene')
        name = flow.step_name(block)
        if on_fail == 'retry' and not m['tried']:
            m['tried'] = 1
            self._event(f'{name} failed, trying once more: {message}', 'warning')
            return True
        m['steps'][block['id']] = 'failed'
        if on_fail == 'skip':
            self._event(f'{name} failed, skipped: {message}', 'warning')
            return True
        if on_fail == 'fail':
            self._finish('failed', f'{name} failed: {message}')
        else:
            self._need('failed', f'{name} failed: {message}')
        return False

    def _do(self, m, block):
        """Do one skill: ('done' | 'skipped' | 'failed' | 'stopped', message)."""
        t, p = block['type'], block['p']
        if t == 'goto':
            return (yield from self._do_goto(m, block))
        if t == 'wait':
            m['until'], end = self._clock.now() + p['sec'], self._clock.mono() + p['sec']
            self._event(f'Waiting {p["sec"]} s')
            while self._clock.mono() < end:
                yield
            self._event(f'Waited {p["sec"]} s')
            return 'done', ''
        if t == 'ask':
            self._need('ask', p['text'])
            return 'stopped', ''
        if t == 'notify':
            self._event(p['text'], notice=True)
            return 'done', ''
        if t == 'photos':
            return (yield from self._do_photos(m, block))
        return (yield from self._do_switch(m, block, lambda: False))

    def _do_goto(self, m, block):
        name = block['p'].get('pin_name') or 'the waypoint'
        m['visit'] += 1
        m.update(want={'visit': m['visit'], 'block_id': block['id']}, leg=None, over=None)
        self._event(f'Going to {name}')
        while True:
            over, leg, nav = m['over'], m['leg'], self._robot.nav()
            if over is not None:
                if not over['ok']:
                    return 'failed', over['message']
                self._event(over['message'] or f'Arrived at {name}')
                return 'done', ''
            over_there = leg is not None and nav['navplan_id'] == leg['navplan_id'] \
                and nav['status'] == 'completed'
            if over_there and leg['last']:
                self._event(f'Arrived at {name}')
                return 'done', ''
            text = ''
            if nav['paused']:
                text = PAUSED
            elif (leg is None or over_there) and not self._link.online():
                text = NO_LINK
            if text != m['waiting']:
                m['waiting'] = text
                if text:
                    self._event(text, 'warning')
                self._changed()
            yield

    def _do_photos(self, m, block):
        m['shot_n'] += 1
        key, pose, at = f'shot_{m["shot_n"]}', self._robot.pose(), self._clock.mono()
        self._dirty.add(m['mission_id'])
        ok, message, *count = yield from _wait(
            self._robot.photos(self._store.folder(m['mission_id'], key)))
        if not ok:
            return 'failed', message
        count, stamp = count[0], self._stamp()
        stamp['at'] -= self._clock.mono() - at
        m['shots'].append({**stamp, 'key': key, 'block_id': block['id'], 'count': count,
                           'pose': pose})
        self._to_upload(m, key, stamp, pose)
        self._event(f'{count} photo{"" if count == 1 else "s"} taken', pose=pose, m=m,
                    block=block['id'])
        return 'done', ''

    def _do_switch(self, m, block, stale):
        """Turn video analytics or a sound on or off."""
        kind, p = block['type'], block['p']
        if kind not in self._skills:
            self._event(f'This robot has no {MISSING[kind]} yet: skipped', 'warning', m=m,
                        block=block['id'])
            return 'skipped', ''
        if kind == 'va':
            self._va_at = self._clock.mono()      # its status may lag: keep _guard_va out of this
            ok, message, *_ = yield from _wait(
                self._robot.va(p['on'], p['detect'] if p['on'] else []))
            if ok:
                m['va'] = block['id'] if p['on'] else None
        else:
            args = {'on': True, 'clip': p['clip'], 'play': p['play']} if p['on'] else SOUND_OFF
            ok, message, *_ = yield from _wait(self._play(args))
            if ok and p['on'] and p['play'] == 'until_resolved':
                if stale():        # resolved while the sound was starting
                    yield from _wait(self._play(m['sound'] or SOUND_OFF))
                else:
                    m['alarm'] = True
            elif ok and (not p['on'] or p['play'] == 'loop'):
                m['sound'] = args if p['on'] else None
        if not ok:
            return 'failed', message
        self._event(flow.step_name(block), m=m, block=block['id'])
        return 'done', ''

    def _play(self, args):
        return self._robot.sound(args['on'], args.get('clip', ''), args.get('play', ''))

    # -- anomalies --------------------------------------------------------------------------------

    def anomaly(self, event):
        """Take one detection: {id, kind, score, at, image: file or ''}."""
        with self._lock:
            self._anomaly(event)
            self._flush()

    def _anomaly(self, event):
        m, kind = self._m, event.get('kind')
        if m is None or m['state'] not in LIVE or not m['va']:
            return
        block = flow.find(m['blocks'], m['va'])
        if not isinstance(kind, str) or kind not in block['p']['detect']:
            return
        if event.get('id'):
            if event['id'] in m['seen']:
                return
            m['seen'] = [*m['seen'][-SEEN_KEPT + 1:], event['id']]
        n, pose, score = len(m['anomalies']) + 1, self._robot.pose(), event.get('score')
        stamp = self._stamp()
        m['anomalies'].append({
            **stamp, 'n': n, 'kind': kind, 'pose': pose, 'va': block['id'],
            'score': score if isinstance(score, (int, float)) else None,
            'image': self._keep_image(m, f'incident_{n}', event.get('image'), stamp, pose)})
        for b in flow.walk(block['blocks']):
            m['steps'].pop(b['id'], None)
        text = f'{ANOMALY.get(kind, kind)} detected'
        if m['state'] == 'paused' or block['p']['next'] == 'report':
            self._event(text, 'warning', notice=True, pose=pose, block=block['id'],
                        also=[m['at']] if m['need'] else [])
            if m['state'] == 'running':
                self._side.append(self._lane(m, block, lambda: m['state'] not in LIVE))
            return
        self._need('anomaly', text, pose, va=block['id'])
        epoch = self._epoch
        self._side.append(self._lane(m, block, lambda: self._epoch != epoch))

    def _keep_image(self, m, key, path, stamp, pose):
        """Move the incident picture into the mission; its key, or None without one."""
        if not path or not isinstance(path, str):
            return None
        try:
            folder = self._store.folder(m['mission_id'], key)
            folder.mkdir(exist_ok=True)
            shutil.move(path, folder / f'incident{os.path.splitext(path)[1] or ".jpg"}')
        except OSError as exc:
            log.warning('incident picture %s lost: %s', path, exc)
            return None
        self._to_upload(m, key, stamp, pose)
        return key

    def _lane(self, m, va, stale):
        """Do the anomaly skills; stale(): the operator has moved on."""
        for b in va['blocks']:
            if stale():
                return
            m['steps'][b['id']] = 'running'
            self._changed(m)
            if b['type'] == 'notify':
                self._event(b['p']['text'], 'warning', notice=True, m=m, block=b['id'])
                how, message = 'done', ''
            elif b['type'] == 'photos':
                how, message = yield from self._do_photos(m, b)
            else:
                how, message = yield from self._do_switch(m, b, stale)
            if how == 'failed':
                self._event(f'{flow.step_name(b)} failed: {message}', 'warning', m=m,
                            block=b['id'])
            m['steps'][b['id']] = how
            self._changed(m)
            yield

    # -- stopping and ending -------------------------------------------------------

    def _need(self, kind, text, pose=None, va=None):
        """Pause until an operator steps in; the robot stops where it is. va: what flagged it."""
        m = self._m
        self._epoch += 1
        self._main = None
        if m['steps'].get(m['at']) == 'running':
            m['steps'][m['at']] = 'waiting'
        m.update(state='paused', want=None, waiting='', until=None, message=text,
                 need={**self._stamp(), 'kind': kind, 'text': text, 'block_id': m['at'],
                       'va': va, 'pose': pose})
        self._event(f'Request intervention: {text}', 'warning' if kind == 'ask' else 'error',
                    pose=pose, block=va or HERE, also=[m['at']] if va else [])

    def _finish(self, state, message):
        m = self._m
        self._epoch += 1
        self._main = None
        if state != 'completed' and m['steps'].get(m['at']) in ('running', 'waiting'):
            m['steps'][m['at']] = 'failed' if state == 'failed' else 'skipped'
        need = m['need']
        m.update(state=state, want=None, need=None, waiting='', until=None, message=message)
        if state == 'failed':
            self._event(message, 'error')
        else:
            self._event(message, block=None, also=[b for b in (m['at'], need.get('va')) if b]
                        if need else [])
        if m['alarm'] or (state != 'completed' and (m['va'] or m['sound'])):
            self._off.append(self._all_off(m))

    def _all_off(self, m):
        """Turn off what the flow never got to turn off."""
        if m['va'] and m['state'] != 'completed':
            yield from _wait(self._robot.va(False, []))
        if m['sound'] or m['alarm']:
            yield from _wait(self._play(SOUND_OFF))
        m.update(va=None, sound=None, alarm=False)
        self._event('Video analytics and sound turned off', m=m, block=None)

    # -- records, reports and files -------------------------------------------------------

    def _changed(self, m=None):
        m = m or self._m
        m['seq'] += 1
        self._dirty.add(m['mission_id'])

    def _event(self, text, severity='info', notice=False, pose=None, m=None, block=HERE,
               also=()):
        """block: its skill, None for the mission itself. also: others it is about."""
        m = m or self._m
        block = m['at'] if block is HERE else block
        self._changed(m)
        m['n'] += 1
        m['events'] = [*m['events'], {
            **self._stamp(), 'n': m['n'], 'severity': severity, 'text': text,
            'block_id': block, 'also': list(also),
            'laps': flow.laps_of(m['blocks'], block, m['laps']) if block else [],
            'notice': notice, 'pose': pose, 'seq': m['seq'],
        }][-EVENTS_KEPT:]

    def _flush(self):
        """Save what changed. A full disk must not stop the mission."""
        for mid in list(self._dirty):
            self._dirty.discard(mid)
            if mid not in self._all:
                continue
            try:
                self._store.save(self._all[mid])
            except OSError as exc:
                log.warning('mission %s not saved: %s', mid, exc)

    def _reports(self):
        online, now = self._link.online(), self._clock.mono()
        if online and not self._was_online:
            self._sent.clear()
            self._upload_at, self._upload_gap = 0.0, UPLOAD_RETRY_SEC[0]
        self._was_online = online
        if not online:
            return
        for mid, m in self._all.items():
            seq, at = self._sent.get(mid, (None, 0.0))
            if m['seq'] > m['acked'] and (seq != m['seq'] or now - at >= RESEND_SEC):
                self._sent[mid] = (m['seq'], now)
                self._link.report(self._report(m))

    def _report(self, m):
        out = copy.deepcopy({k: m[k] for k in REPORT_KEYS})
        out.update(sent_at=self._clock.now(), clock=self._clock.tag)
        out['events'] = [{k: v for k, v in e.items() if k != 'seq'} for e in m['events']]
        return out

    @staticmethod
    def _to_upload(m, key, stamp, pose):
        """Queue a photo set; it goes once C2 has confirmed the report that lists it."""
        m['uploads'].append({**stamp, 'key': key, 'pose': pose, 'seq': m['seq'] + 1})

    def _uploads(self):
        """Send the oldest photo set to C2, one at a time."""
        now = self._clock.mono()
        if self._upload is not None:
            mid, key, future = self._upload
            if not future.done():
                return
            self._upload = None
            how = 'retry' if future.cancelled() or future.exception() else future.result()
            if how == 'retry':
                self._upload_at = now + self._upload_gap
                self._upload_gap = min(self._upload_gap * 2, UPLOAD_RETRY_SEC[1])
                return
            self._upload_at, self._upload_gap = 0.0, UPLOAD_RETRY_SEC[0]
            m = self._all[mid]
            m['uploads'] = [u for u in m['uploads'] if u['key'] != key]
            self._dirty.add(mid)
            if how == 'refused':
                self._event('C2 did not take these photos', 'warning', m=m, block=None)
        if now < self._upload_at or not self._link.online():
            return
        for mid, m in self._all.items():
            if m['uploads'] and m['uploads'][0].get('seq', 0) <= m['acked']:
                u = m['uploads'][0]
                self._upload = (mid, u['key'], self._link.upload(
                    mid, u['key'], self._store.folder(mid, u['key']), u['at'], u['pose']))
                return

    def _forget(self):
        """Drop ended missions C2 has heard everything about."""
        if self._side or self._off or self._leg_driving():
            return
        for mid, m in list(self._all.items()):
            if m['state'] not in LIVE and m['acked'] >= m['seq'] and not m['uploads']:
                del self._all[mid]
                self._sent.pop(mid, None)
                self._store.drop(mid)

    def view(self):
        """Return the current mission (or the last one, once ended), or None."""
        with self._lock:
            return copy.deepcopy(self._m)
