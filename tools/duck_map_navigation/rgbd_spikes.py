"""Short echoes contradicted by a paired image and repeated local background ranges."""
import json
import math
import os
import time
from collections import deque
from pathlib import Path

VIEW_FILE = Path('/run/duck-mobile/approach-view.json')


def validate_view(view):
    def finite_vector(values, size):
        return isinstance(values, list) and len(values) == size and all(
            type(v) in (int,float) and math.isfinite(v) for v in values)
    if not isinstance(view, dict) or not finite_vector(view.get('pose'),3) or not finite_vector(view.get('head'),4):
        raise ValueError('影格姿態無效')
    if not finite_vector(view.get('background'),64) or not all(0 <= v <= 4000 for v in view['background']):
        raise ValueError('背景距離無效')
    if type(view.get('seq')) is not int or type(view.get('face_mm')) not in (float,int) or not 100 <= view['face_mm'] <= 1500:
        raise ValueError('箱面量測無效')
    margin=view.get('face_margin_mm')
    if type(margin) not in (float,int) or not math.isfinite(margin) or margin<18:
        raise ValueError('箱面深度範圍無效')
    zones=view.get('surface_zones',[])
    if not isinstance(zones,list) or len(zones)>64 or any(type(z) is not int or not 0<=z<64 for z in zones):
        raise ValueError('箱面格編號無效')
    if view.get('rgb_corridor','unknown') not in ('clear','unknown','obstructed'):
        raise ValueError('走道影像判讀無效')
    return view


def publish(view):
    validate_view(view)
    tmp = VIEW_FILE.with_suffix('.tmp')
    tmp.write_text(json.dumps(dict(view, received=time.monotonic())), encoding='utf8')
    os.replace(tmp, VIEW_FILE)


class ImageRangeFilter:
    def __init__(self):
        self.history = deque(maxlen=12)
        self.last_seq = None
        self.events = deque(maxlen=16)
        self.restored = []

    def apply(self, frame, head, pose, view, body_zones=None):
        seq = frame['seq']
        if self.last_seq is not None and seq != self.last_seq + 1:
            self.history.clear()
        self.last_seq = seq
        depths = [mm if status in (5,9) and mm > 0 else 0
                  for mm,status in zip(frame['distance_mm'], frame['status'])]
        excluded = []
        fringe = []
        self.restored = []
        if view and view.get('rgb_corridor')!='obstructed' and 0 <= seq-view['seq'] <= 100 and len(self.history)>=2:
            steady = (math.dist(pose[:2], view['pose'][:2]) <= .018
                      and abs(math.remainder(pose[2]-view['pose'][2], 2*math.pi)) <= .06
                      and max(abs(a-b) for a,b in zip(head,view['head'])) <= .075)
            if steady:
                face=view['face_mm']
                margin=max(view['face_margin_mm'],face*.16)
                surface={i for i in view.get('surface_zones',[]) if depths[i] and abs(depths[i]-face)<=margin}
                rows={i//8 for i in surface}
                cols={i%8 for i in surface}
                if surface and body_zones is None:
                    from body_occlusion import body_occlusion_cells
                    body_zones=body_occlusion_cells()
                # A paired target surface can witness a mixed return at the edge of
                # this unit's known housing occlusion, even when the bad pixel was
                # outside the projected RGB point cloud. Never mask the target itself.
                if (view.get('rgb_corridor')=='clear' and len(surface)>=4
                        and len(rows)>=2 and len(cols)>=2 and body_zones):
                    for i,mm in enumerate(depths):
                        row,col=divmod(i,8)
                        if not (mm>0 and row<min(rows) and min(rows)-row<=2
                                and col in cols and i not in body_zones):continue
                        ring=[j for j in range(64) if j!=i and abs(j//8-row)<=1 and abs(j%8-col)<=1]
                        if not any(j in body_zones for j in ring):continue
                        prior=[sample[i] for sample in self.history if sample[i]>0]
                        if not prior:continue
                        if (frame['status'][i]==5 and mm>face+60 and min(prior)<face-margin
                                and sum(depths[j]>face+60 for j in ring)>=2):
                            self.restored.append(i)
                        if mm>=face-margin:continue
                        matched=[j for j in ring if j not in body_zones and 0<depths[j]<face-margin
                                 and abs(depths[j]-mm)<=max(35,mm*.2)]
                        # Two strong adjacent returns veto immediately. A mixed-quality pair
                        # also vetoes if the same pair indicated this surface in the preceding frame.
                        if any((frame['status'][i]==frame['status'][j]==5) or
                               (self.history and abs(self.history[-1][i]-mm)<=35 and
                                abs(self.history[-1][j]-mm)<=35) for j in matched):continue
                        if sum(depths[j]>=face-margin for j in ring)<2:continue
                        # A stable single-cell foreground still vetoes. Look for an
                        # incompatible second range on this same ray, while the face is intact.
                        short_returns=[v for v in prior+[mm] if v<face-margin]
                        if max(short_returns)-min(short_returns)<max(60,face*.20):continue
                        fringe.append(i)
                for i, background in enumerate(view['background']):
                    mm=frame['distance_mm'][i]
                    adjacent=[j for j in range(64) if j!=i and abs(j//8-i//8)<=1 and abs(j%8-i%8)<=1]
                    if (background and frame['status'][i] in (4,5,9) and mm>view['face_mm']+60
                            and abs(mm-background)<=max(35,.20*background)
                            and i not in self.restored and sum(depths[j]>view['face_mm']-25 for j in adjacent)>=2):
                        self.restored.append(i)
                    if (not background or frame['status'][i] not in (4,5,6,9,10,12,13)
                            or not 0<mm<min(view['face_mm']-view['face_margin_mm'],background-100)):
                        continue
                    if any(frame['status'][j] in (4,5,6,9,10,12,13) and 0<frame['distance_mm'][j]
                           and abs(frame['distance_mm'][j]-mm)<=35 for j in adjacent):
                        continue
                    if sum(depths[j] >= view['face_mm']-25 for j in adjacent)<2:
                        continue
                    tolerance=max(35,background*.16)
                    # A new object may enter even a previously clear view. Require a
                    # directly measured background on this exact ray within two exposures.
                    if any(old[i]>0 and abs(old[i]-background)<=tolerance for old in list(self.history)[-2:]):
                        excluded.append(i)
        self.history.append(depths)
        excluded=sorted(set(excluded).union(fringe))
        if not excluded:
            return frame
        status=list(frame['status'])
        for i in excluded:status[i]=0
        self.events.append(dict(seq=seq, image_tof_seq=view['seq'], zones=excluded,
                                mm=[frame['distance_mm'][i] for i in excluded],surface_fringe=fringe))
        return dict(frame,status=status)


def current_view():
    try:
        view=json.loads(VIEW_FILE.read_bytes())
        if 0 <= time.monotonic()-view['received'] <= 6:
            return validate_view(view)
    except (OSError,ValueError,TypeError,KeyError):
        pass
    return None
