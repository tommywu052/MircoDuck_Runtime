"""Observation lifetime and stationary object identity for one approach skill."""
import asyncio
from contextlib import asynccontextmanager, suppress
from contextvars import ContextVar
import uuid

import aiohttp

from . import target_range
from .devices import configured


active = ContextVar('duck_approach_sensors', default=None)


def current(duck):
    session = active.get()
    return session if session is not None and session.duck is duck else None


class ApproachSensors:
    def __init__(self, duck, target, event):
        self.duck, self.target, self.event = duck, target, event
        self.owner = uuid.uuid4().hex
        self.reference = None
        self.legacy = False
        self.confirmed = False

    async def control(self, action):
        origin = self.duck.rgbd or configured()['duck1']['rgbd']
        headers = {'Origin':origin, 'X-Duck-Camera':'1', 'X-Duck-Observation':'mission',
                   'X-Duck-Lease':self.owner}
        op = 'poll' if self.legacy else 'lease'
        async with self.duck.http.post(origin+'/native/rgbd/'+op, json=dict(action=action),
                                       headers=headers, allow_redirects=False,
                                       timeout=aiohttp.ClientTimeout(total=2)) as response:
            if op == 'lease' and response.status in (404,405):
                self.legacy = True
                return
            response.raise_for_status()
            await response.read()
            if action=='hold' and not self.confirmed:
                self.confirmed=True
                self.event('持續訂閱取像',mode='legacy_poll' if self.legacy else 'lease',renew_s=2)

    async def heartbeat(self):
        while True:
            try:
                await self.control('hold')
            except (aiohttp.ClientError, OSError, TimeoutError) as error:
                self.event('續訂待重試', error=type(error).__name__)
            await asyncio.sleep(2)

    @asynccontextmanager
    async def subscribe(self):
        token = active.set(self)
        worker = asyncio.create_task(self.heartbeat())
        try:
            yield
        finally:
            active.reset(token)
            worker.cancel()
            with suppress(asyncio.CancelledError):
                await worker
            # An older board also releases a crashed or disconnected client's
            # leases after five seconds. Never stop the independent UI viewer.
            if self.legacy:
                self.event('已停止續訂', release='legacy_expiry_5s')
            else:
                try:
                    await self.control('release')
                    self.event('已釋放取像訂閱', release='acknowledged' if not self.legacy else 'legacy_expiry_5s')
                except (aiohttp.ClientError, OSError, TimeoutError) as error:
                    self.event('已停止續訂', release='expiry_5s', error=type(error).__name__)
            self.reference = None

    def match(self, jpeg, result, pair, *, range_probe=False):
        """Reuse identity for a stationary range probe; always measure its own depth."""
        if self.reference is None:
            return None, '尚無已辨識的目標框'
        import cv2
        import numpy as np
        previous_jpeg, previous = self.reference
        candidate = dict(result, box=previous['box'], observation=previous['observation'])
        if not target_range.same_stationary_view(previous,candidate):
            return None, '姿態或影格序號改變'
        images = [cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_GRAYSCALE)
                  for data in (previous_jpeg,jpeg)]
        if any(im is None or im.shape != (pair['height'],pair['width']) for im in images):
            return None, '影像尺寸不符'
        h,w = images[0].shape
        l,t,r,b = np.rint(np.array(candidate['box'])*[w-1,h-1,w-1,h-1]).astype(int)
        dx,dy=(r-l)//10,(b-t)//10
        if r-l-2*dx<12 or b-t-2*dy<12:
            return None, '框內紋理不足'
        crops = [im[t+dy:b-dy,l+dx:r-dx] for im in images]
        # A flat patch can give a perfect normalized correlation for unrelated images.
        if min(im.std() for im in crops)<8:
            return None, '框內紋理不足'
        similarity=float(cv2.matchTemplate(crops[1],crops[0],cv2.TM_CCOEFF_NORMED).item())
        if similarity<.95:
            return None, '框內外觀改變'
        evidence = {}
        candidate['cells']=[dict(p) for p in candidate['cells']]
        candidate['local_ground']=target_range.local_ground(candidate['cells'],candidate['box'],w,h)
        used, mm = target_range.associate(candidate['cells'],candidate['box'],w,h,
                                           evidence=evidence,outline=pair.get('outline'))
        candidate.update(association=evidence,used=[[c['row'],c['col']] for c in used],distance_mm=mm)
        if range_probe and previous['distance_mm'] is None:
            return dict(reference_rgb=previous['camera_sequence'],reference_tof=previous['tof_sequence'],
                        similarity=round(similarity,4),identity_only=True,measurement=(used,mm,evidence)),None
        if previous['distance_mm'] is not None and mm is not None:
            if abs(mm-previous['distance_mm'])>30 or not set(map(tuple,previous['used'])).intersection(map(tuple,candidate['used'])):
                return None, '新深度與箱面不符'
        elif previous['distance_mm'] is None and mm is None:
            first,second=target_range.repeated_measured_plane(previous,candidate)
            if second is None:
                first,second=target_range.repeat_above_ground(previous,candidate)
                if second is None:return None, '兩張深度尚未確認相同表面'
        else:
            measured,missing=(previous,candidate) if mm is None else (candidate,previous)
            if target_range.witness_surface(missing,measured) is None:
                return None, '新深度尚未確認相同表面'
        return dict(reference_rgb=previous['camera_sequence'],reference_tof=previous['tof_sequence'],
                    similarity=round(similarity,4),measurement=(used,mm,evidence)), None
