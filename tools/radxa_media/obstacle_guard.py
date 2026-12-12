"""Board-local forward ToF guard. No bus access, torque enabling or timer writes."""
import math
import time
from collections import deque


ZERO = {'vx': 0., 'vy': 0., 'vyaw': 0.}
# Unit 1: user-selected six cells in the unrotated web grid (1-based rows/cols:
# 3/1, 4/1, 4/2, 5/1, 5/2, 6/1). These are blind zones, never clear evidence.
IGNORED_CELLS = frozenset((16, 24, 25, 32, 33, 40))
MIN_OBSTACLE_CELLS = 4


def connected_cells(cells):
    """Keep only components of >=4 cells joined horizontally or vertically."""
    remaining, result = set(cells), set()
    while remaining:
        component = {remaining.pop()}
        todo = list(component)
        while todo:
            i = todo.pop()
            neighbors = [i-8, i+8]
            if i % 8: neighbors.append(i-1)
            if i % 8 < 7: neighbors.append(i+1)
            for j in neighbors:
                if j in remaining:
                    remaining.remove(j)
                    component.add(j)
                    todo.append(j)
        if len(component) >= MIN_OBSTACLE_CELLS:
            result.update(component)
    return result


class ObstacleGuard:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.at = -1e9
        self.seq = None
        self.level = 'unknown'
        self.reason = '等待 ToF 資料'
        self.nearest = None
        self.valid = 0
        self.clear_frames = 0
        self.latched = False
        self.phase_at = None
        self.turn_sign = 1
        self.interventions = 0
        self.last_output = dict(ZERO)
        self.history = deque(maxlen=4)
        self.confirmation = {'hits': 0, 'required': 3, 'span_ms': 0., 'minimum_ms': 120}
        self.suspected = False

    def unavailable(self, reason='ToF 資料中斷'):
        self.at = -1e9
        self.level, self.reason = 'unknown', reason
        self.clear_frames = 0
        self.phase_at = None
        self.history.clear()

    def accept(self, f):
        # A repeated sequence never refreshes the freshness deadline.
        if (f.get('rows'), f.get('cols')) != (8, 8):
            raise ValueError('Expected 8x8 ToF')
        for key in ('distance_mm', 'status', 'nb_target_detected'):
            a = f.get(key)
            if not isinstance(a, list) or len(a) != 64:
                raise ValueError('Incomplete ToF frame')
            if any(type(v) not in (int, float) or not math.isfinite(v) for v in a):
                raise ValueError('Non-finite ToF frame')
        if type(f.get('seq')) is not int:
            raise ValueError('Missing sequence')
        if self.seq is not None and f['seq'] <= self.seq:
            return
        now = self.clock()
        if now-self.at > .35:
            self.history.clear()
        self.seq, self.at = f['seq'], now
        reliable = {}
        for i, (d, s, n) in enumerate(zip(f['distance_mm'], f['status'], f['nb_target_detected'])):
            if i in IGNORED_CELLS:
                continue
            if n > 0 and 0 < d <= 4000:
                if s == 5:
                    reliable[i] = d
        self.valid = len(reliable)
        self.nearest = min(reliable.values(), default=None)
        near = {i for i, d in reliable.items() if d < 350}
        clustered = connected_cells(near)
        emergency = connected_cells({i for i, d in reliable.items() if d < 180})
        warning = connected_cells({i for i, d in reliable.items() if d < 600})
        self.history.append((now, clustered, emergency))
        # Vote at the SAME cell, not across unrelated flickering pixels.
        def vote(cells, index, window, required, seconds):
            records = list(self.history)[-window:]
            best = (0, 0.)
            persistent = set()
            for cell in cells:
                hits = [t for t, *sets in records if now-t <= .3 and cell in sets[index]]
                span = hits[-1]-hits[0] if hits else 0.
                best = max(best, (len(hits), span))
                if len(hits) >= required and span+1e-9 >= seconds:
                    persistent.add(cell)
            return bool(connected_cells(persistent)), best
        regular_ok, regular = vote(clustered, 0, 4, 3, .12)
        urgent_ok, urgent = vote(emergency, 1, 3, 2, .06)
        urgent_case = bool(emergency)
        hits, span = urgent if urgent_case else regular
        self.confirmation = {'hits': hits, 'required': 2 if urgent_case else 3,
                             'span_ms': round(span*1000, 1), 'minimum_ms': 60 if urgent_case else 120}
        self.suspected = bool(emergency or clustered) and not (regular_ok or urgent_ok)
        if urgent_ok or regular_ok:
            self.level, self.reason = 'blocked', '前方障礙：停止並避讓'
        elif self.suspected and self.valid >= 8:
            self.level, self.reason = 'warning', '疑似障礙：減速，等待跨幀確認'
        elif self.valid < 8:
            self.level, self.reason = 'unknown', 'ToF 可靠資料不足：禁止前進'
        elif warning:
            self.level, self.reason = 'warning', '前方接近障礙：減速'
        else:
            self.level, self.reason = 'clear', '前方量測未見近距離障礙'
        self.clear_frames = self.clear_frames+1 if self.level == 'clear' else 0

    def status(self):
        fresh = self.clock()-self.at <= .35
        return {'enabled': True, 'fresh': fresh,
                'level': self.level if fresh else 'unknown',
                'message': self.reason if fresh else 'ToF 過期／未連線：禁止前進',
                'nearest_mm': self.nearest if fresh else None, 'valid_cells': self.valid if fresh else 0,
                'latched': self.latched, 'avoiding': self.phase_at is not None,
                'interventions': self.interventions, 'output': self.last_output,
                'stop_mm': 350, 'warning_mm': 600, 'stale_s': .35,
                'ignored_cells': sorted(IGNORED_CELLS),
                'minimum_obstacle_cells': MIN_OBSTACLE_CELLS,
                'confirmation': self.confirmation if fresh else None,
                'suspected': self.suspected if fresh else False,
                'rear_and_sides_observed': False}

    def cancel(self):
        self.phase_at = None

    def filter(self, requested, *, allowed, head_forward, manual_changed=False):
        now = self.clock()
        out = {k: float(requested.get(k, 0)) for k in ZERO}
        if any(not math.isfinite(v) for v in out.values()):
            out = dict(ZERO)
        moving = any(abs(v) > .001 for v in out.values())
        s = self.status()
        if not allowed:
            self.cancel()
            self.last_output = dict(ZERO)
            return dict(ZERO)
        if manual_changed:
            self.cancel()
        # Reverse and turning are operator escape commands, never proof of rear clearance.
        escape = out['vx'] < -.001 or (out['vx'] <= .001 and (abs(out['vy']) > .001 or abs(out['vyaw']) > .001))
        if escape:
            self.cancel()
        if not s['fresh'] or not head_forward or s['level'] == 'unknown':
            self.cancel()
            if out['vx'] > .001:
                self.latched = True
            out = {'vx': max(-.06, min(0., out['vx'])), 'vy': 0.,
                   'vyaw': max(-.4, min(.4, out['vyaw'])) if out['vx'] <= 0 else 0.}
        elif s['level'] == 'blocked':
            if self.valid < 8:
                self.cancel()
            if out['vx'] > .001 and not self.latched:
                self.latched = True
                self.interventions += 1
                # Only one short exploratory maneuver per encounter. No blind repeat.
                self.phase_at = now if self.valid >= 8 else None
            if self.phase_at is not None and not escape:
                t = now-self.phase_at
                if t < .15:
                    out = dict(ZERO)
                elif t < .5:
                    out = {**ZERO, 'vx': -.06}
                elif t < .95 and self.nearest is not None and self.nearest >= 180:
                    out = {**ZERO, 'vyaw': self.turn_sign*.4}
                else:
                    out = dict(ZERO)
                    self.cancel()
                    self.turn_sign *= -1
            elif escape:
                out = {'vx': max(-.06, min(0., out['vx'])),
                       'vy': max(-.06, min(.06, out['vy'])),
                       'vyaw': max(-.4, min(.4, out['vyaw'])) if self.nearest >= 180 else 0.}
            else:
                out = dict(ZERO)
        else:
            # A clear frame during the maneuver stops it; never resume old forward input.
            self.cancel()
            if self.latched:
                if not moving and self.clear_frames >= 3:
                    self.latched = False
                out = {**out, 'vx': min(0., out['vx'])}
            if s['level'] == 'warning':
                out = {k: max(-limit, min(limit, out[k])) for k, limit in (('vx', .06 if self.suspected else .08), ('vy', .06), ('vyaw', .4))}
        self.last_output = out
        return out
