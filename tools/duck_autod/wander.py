"""Bounded map wandering, adapted from Pollen autod's pick_goal (Apache-2.0).

No sockets or actuators here. Production and physics simulation share this picker.
Only fully observed swept paths qualify; unknown space is never a fallback goal.
"""
from collections import Counter
import math
import random

REVISION = 'duck-autod-v1'
UPSTREAM = '094d4bb4af31ec181156e1ea772437fdd7a55978'


class Wander:
    def __init__(self, origin, radius=1.5, seed=7):
        if len(origin) != 2 or not all(math.isfinite(x) for x in origin):
            raise ValueError('Invalid origin')
        if not math.isfinite(radius) or not .5 <= radius <= 2.:
            raise ValueError('活動半徑須為 0.5～2 公尺')
        self.origin = list(origin)
        self.radius = radius
        self.rng = random.Random(seed)
        self.visits = Counter()
        self.blocked = []
        self.last_visit = None

    def visit(self, pose, now):
        # Sample by elapsed time, independent of control/poll frequency.
        if self.last_visit is None or now - self.last_visit >= .5:
            self.visits[self.cell(pose)] += 1
            self.last_visit = now

    @staticmethod
    def cell(p):
        return math.floor(p[0] / .5), math.floor(p[1] / .5)

    def remember_block(self, point, now):
        self.blocked.append((list(point[:2]), now))

    def inside(self, pose):
        return math.dist(pose[:2], self.origin) <= self.radius

    def pick(self, pose, grid, now):
        if not self.inside(pose):
            raise ValueError('活動範圍已超出，請停止並重新定位')
        self.blocked = [(p, t) for p, t in self.blocked if now - t <= 300.]
        offset = self.rng.uniform(-math.pi / 16, math.pi / 16)
        candidates = []
        for k in range(16):
            heading = pose[2] + offset + math.tau * k / 16
            for distance in (.5, .8, 1.):
                end = [pose[0] + distance * math.cos(heading),
                       pose[1] + distance * math.sin(heading)]
                if not self.inside(end) or not grid.safe(end):
                    continue
                # Check full radius even at departure; no advisory connectors.
                if not grid.line(pose[:2], end):
                    continue
                steps = math.ceil(distance / .1)
                path = [[pose[j] + (end[j] - pose[j]) * i / steps for j in (0, 1)]
                        for i in range(steps + 1)]
                if any(math.dist(p, b) < .4 for p in path[1:] for b, _ in self.blocked):
                    continue
                dwell = sum(self.visits[self.cell(p)] for p in path) / len(path)
                turn = abs(math.atan2(math.sin(heading-pose[2]), math.cos(heading-pose[2]))) / math.pi
                score = dwell - .5 * distance + .6 * turn + self.rng.uniform(0, .15)
                candidates.append((score, end))
        # Pollen's fallback point is deliberately removed: no valid path => rest.
        return min(candidates, key=lambda p: p[0])[1] if candidates else None
