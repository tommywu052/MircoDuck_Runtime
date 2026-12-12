"""Recover compact, dim red spots before the existing native laser detector.

The native worker owns calibrated rays, floor projection, target memory and
motion. Its fixed brightness/chroma cutoffs miss some visible laser dots. This
module normalizes only a locally contrasting, bounded red component confirmed
in consecutive fresh frames. It never changes the shared camera/preview buffer.
UYVY coordinates stay in the sensor frame; no resize or rotation is applied.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

REVISION = 'compact-red-v1'
WIDTH, HEIGHT = 640, 360


@dataclass(frozen=True)
class Spot:
    x: float
    y: float
    area: int
    contrast: float
    cells: tuple


def candidates(raw):
    if len(raw) != WIDTH * HEIGHT * 2:
        raise ValueError('Expected a tightly packed 640x360 UYVY frame')
    image = np.frombuffer(raw, np.uint8).reshape(HEIGHT, WIDTH // 2, 4)
    u = image[:, :, 0].astype(np.int16)
    v = image[:, :, 2].astype(np.int16)
    y = np.maximum(image[:, :, 1], image[:, :, 3])
    # A loose connected support mask prevents a saturated fragment of a larger
    # red object (print, fabric, packaging) from masquerading as a small spot.
    support = ((v >= 138) & (u <= 152) & (v-u >= 10) & (y >= 25)).astype(np.uint8)
    # Cr alone also admits orange/copper highlights. Red must dominate the
    # blue deficit as well, keeping the core near the red chroma axis.
    red_axis = 2*(v-128) >= 3*(128-u)
    core = (v >= 146) & (u <= 148) & (v-u >= 18) & (y >= 35) & red_axis
    count, labels, stats, _ = cv2.connectedComponentsWithStats(support, 8)
    spots = []
    for label in range(1, count):
        x0, y0, w, h, area = map(int, stats[label])
        w_px = w * 2
        if not 5 <= area <= 100 or not 3 <= w_px <= 20 or not 3 <= h <= 20:
            continue
        if max(w_px / h, h / w_px) > 2.5 or area / (w*h) < .28:
            continue
        # Require a complete neutral ring: partial components at an image edge
        # cannot be compared reliably to their surroundings.
        if x0 < 3 or y0 < 6 or x0+w+3 > WIDTH//2 or y0+h+6 > HEIGHT:
            continue
        region = labels[y0:y0+h, x0:x0+w] == label
        strong = region & core[y0:y0+h, x0:x0+w]
        sy, sx = np.where(strong)
        if len(sx) < 4:
            continue
        # All four sides must fade back toward the surroundings. A red edge
        # beside a bright/neutral patch fails this even if its area is small.
        sides = (
            v[y0-6:y0, x0-3:x0+w+3],
            v[y0+h:y0+h+6, x0-3:x0+w+3],
            v[y0:y0+h, x0-3:x0],
            v[y0:y0+h, x0+w:x0+w+3],
        )
        red = v[y0:y0+h, x0:x0+w][strong]
        contrast = float(red.mean() - max(float(np.median(s)) for s in sides))
        if contrast < 14:
            continue
        weights = red.astype(float) - 128
        cx = float(np.average(sx+x0, weights=weights)*2 + .5)
        cy = float(np.average(sy+y0, weights=weights))
        cells = tuple(zip((sy+y0).tolist(), (sx+x0).tolist()))
        spots.append(Spot(cx, cy, len(sx), contrast, cells))
    return sorted(spots, key=lambda s: s.contrast, reverse=True)


class LaserVisibility:
    def __init__(self):
        self.previous = None
        self.stamp = None
        self.hits = 0

    def prepare(self, raw, stamp):
        spots = candidates(raw)
        info = dict(revision=REVISION, candidates=len(spots), confirmed=False,
                    normalized=False, sensor_px=None)
        valid_time = isinstance(stamp, (int, float)) and math.isfinite(stamp)
        if not valid_time or not spots:
            self.previous, self.stamp, self.hits = None, None, 0
            return raw, info
        # Do not choose between similarly strong candidates on acquisition.
        # Ambiguous red objects must not acquire control through this fallback.
        if len(spots) > 1 and spots[0].contrast - spots[1].contrast < 6:
            self.previous, self.stamp, self.hits = None, None, 0
            info['ambiguous'] = True
            return raw, info
        spot = spots[0]
        consecutive = (self.previous is not None and self.stamp is not None
                       and 0 < stamp-self.stamp < .25
                       and math.hypot(spot.x-self.previous.x, spot.y-self.previous.y) <= 24)
        self.hits = self.hits+1 if consecutive else 1
        self.previous, self.stamp = spot, stamp
        info.update(sensor_px=[round(spot.x, 2), round(spot.y, 2)],
                    contrast=round(spot.contrast, 2), pixels=spot.area,
                    consecutive=self.hits, confirmed=self.hits >= 2)
        if self.hits < 2:
            return raw, info
        # A private copy boosts only the observed component's samples to the
        # worker's normal bright-red range. Location, camera intrinsics and all
        # downstream tracking/safety behavior stay with the existing worker.
        normalized = np.frombuffer(raw, np.uint8).reshape(HEIGHT, WIDTH//2, 4).copy()
        for row, col in spot.cells:
            normalized[row, col, 0] = min(int(normalized[row, col, 0]), 100)
            normalized[row, col, 1] = max(int(normalized[row, col, 1]), 200)
            normalized[row, col, 2] = max(int(normalized[row, col, 2]), 220)
            normalized[row, col, 3] = max(int(normalized[row, col, 3]), 200)
        info['normalized'] = True
        return normalized.tobytes(), info
