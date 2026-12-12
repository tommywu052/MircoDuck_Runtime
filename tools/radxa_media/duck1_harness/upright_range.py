"""Acquire a narrow upright surface using direct ToF and independent floor geometry."""
import math
from statistics import median

import cv2
import numpy as np

from .motion_limits import FORWARD_HEAD_YAW_RAD
from .preflight import finite


def floor_contact(sample):
    """Project the visible base of a grounded object onto the measured local floor."""
    plane = sample.get('local_ground') or {}
    zones = set(map(tuple, plane.get('anchor_zones', [])))
    anchors = [p for p in sample['cells'] if (p['row'], p['col']) in zones]
    if len(anchors) < 8:
        return None
    pixels = np.float32([[p['u'], p['v']] for p in anchors])
    body = np.float32([[p['front_mm'], p['left_mm']] for p in anchors])
    transform, mask = cv2.findHomography(pixels, body, cv2.RANSAC, 20.)
    if transform is None or mask is None:
        return None
    fitted = pixels[mask.ravel().astype(bool)]
    if len(fitted) < max(8, .75 * len(anchors)):
        return None
    left, _, right, bottom = sample['box']
    if bottom >= .98:
        return None
    base = ((left + right) * .5 * (sample['width'] - 1), bottom * (sample['height'] - 1))
    # Allow extrapolation by at most a little over one observed grid spacing.
    grid = {(p['row'], p['col']): p for p in anchors}
    spacings = [abs(p['v'] - grid[r+1, c]['v']) for (r, c), p in grid.items() if (r+1, c) in grid]
    if not spacings or cv2.pointPolygonTest(cv2.convexHull(fitted), base, True) < -1.25 * median(spacings):
        return None
    contact = cv2.perspectiveTransform(np.float32([[base]]), transform)[0, 0]
    if not np.isfinite(contact).all() or contact[0] <= 0:
        return None
    return tuple(map(float, contact))


def cup_probe_target(target):
    name=target.casefold()
    return 'nvidia' in name and any(noun in name for noun in ('杯','cup','tumbler','mug'))


def probe_floor_evidence(samples,goal_cm):
    """Two floor intersections can bound one exploratory move, never certify arrival."""
    from .target_range import same_stationary_view
    if len(samples)<2 or not finite(goal_cm):return None
    last=samples[-1]
    def candidate(s):
        rgb=s.get('observation') or {}
        box=s.get('box')
        head=s.get('range_head') or []
        if (not s.get('verified_sensor_pair') or not rgb.get('found') or rgb.get('occluded')
                or rgb.get('confidence',0)<.55 or not box or len(head)<3 or abs(head[2])>FORWARD_HEAD_YAW_RAD
                or not (0<box[0]<.5<box[2]<1) or not (0<box[1]<box[3]<.98)):
            return None
        contact=floor_contact(s)
        if contact is None or contact[0]/10<goal_cm+10 or abs(contact[1])>50:return None
        return contact
    now=candidate(last)
    if now is None:return None
    for previous in reversed(samples[:-1]):
        other=candidate(previous)
        if other is not None and same_stationary_view(previous,last) and math.dist(now,other)<=30:
            return dict(rgb=[previous['camera_sequence'],last['camera_sequence']],
                        tof=[previous['tof_sequence'],last['tof_sequence']],
                        floor_forward_cm=[round(other[0]/10,2),round(now[0]/10,2)])
    return None


def vertical_surface(first, current, goal_cm):
    from .target_range import same_stationary_view
    if not finite(goal_cm) or not all(s.get('verified_sensor_pair') and s.get('box') and
            s.get('observation', {}).get('found') and s['observation'].get('confidence', 0) >= .55 and
            not s['observation'].get('occluded') and s.get('local_ground') for s in (first, current)):
        return None
    if not same_stationary_view(first, current):
        return None
    left, top, right, bottom = current['box']
    width, height = current['width'] - 1, current['height'] - 1
    band = current['local_ground']['band_mm']
    interior = [p for p in current['cells'] if p['kind'] == 'hit' and
                left+.05*(right-left) <= p['u']/width <= right-.05*(right-left) and
                top+.05*(bottom-top) <= p['v']/height <= bottom-.12*(bottom-top) and
                p.get('local_ground_height_mm', 0) > 2*band]
    if len(interior) != 2:
        return None
    upper, lower = sorted(interior, key=lambda p: p['row'])
    if (upper['col'] != lower['col'] or upper['row']+1 != lower['row'] or
            upper['local_ground_height_mm']-lower['local_ground_height_mm'] < 25 or
            abs(upper['front_mm']-lower['front_mm']) > 20 or abs(upper['left_mm']-lower['left_mm']) > 20):
        return None
    gap = median(p['front_mm'] for p in interior)
    if gap <= 10*(goal_cm+12):
        return None  # Acquisition only. Parking requires a new direct range.
    # The surface ends at the side of the RGB silhouette. Require a measured
    # farther return nearby at the same height, not another part of a wall.
    if not any(p['row'] in (upper['row'], lower['row']) and
               0 < max(left-p['u']/width, p['u']/width-right) < right-left and
               p.get('front_mm', 0) > gap+60 for p in current['cells']):
        return None
    lateral = median(p['left_mm'] for p in interior)
    contacts = [floor_contact(s) for s in (first, current)]
    if any(p is None for p in contacts) or math.dist(*contacts) > 30:
        return None
    tan_x = (current.get('rgb_half_fov_tan') or [0])[0]
    if not tan_x or any(abs(x-gap)>30 or abs(y-lateral)>gap*tan_x*(right-left)+10 for x,y in contacts):
        return None
    cells = [[p['row'], p['col']] for p in (upper, lower)]
    evidence = dict(method='upright_column_ground_contact', ground_rgb=[first['camera_sequence'], current['camera_sequence']],
                    ground_tof=[first['tof_sequence'], current['tof_sequence']],
                    ground_contact_mm=[[round(v, 1) for v in p] for p in contacts])
    return dict(current, used=cells, distance_mm=round(gap,2), face_lateral_cm=max(abs(p['left_mm']) for p in interior)/10,
                association={**current['association'], **evidence},
                message=f'影格 #{current["camera_sequence"]} 兩格上下相鄰的物面回波，前緣距離 {gap/10:.2f} cm；兩張靜止影格的框底地面投影一致')


def forward_witness(side, current, goal_cm):
    """New forward hit on the previously ranged patch while the feet remain stationary."""
    if (not finite(goal_cm) or side.get('association', {}).get('method')!='upright_column_ground_contact'
            or not current.get('verified_sensor_pair') or not current.get('local_ground')
            or not current.get('box') or not current.get('observation', {}).get('found')
            or current['observation'].get('occluded') or current['observation'].get('confidence',0)<.55
            or current['camera_sequence']<=side['camera_sequence'] or current['tof_sequence']<=side['tof_sequence']
            or abs(current['range_head'][2])>FORWARD_HEAD_YAW_RAD):
        return None
    prev, now = side['range_pose'], current['range_pose']
    if math.dist(prev[:2],now[:2])>.01 or abs(math.remainder(prev[2]-now[2],2*math.pi))>.035:
        return None
    def world_xy(p,s):
        x,y,yaw=s['range_pose']
        fwd=p['front_mm']+s['front_extent_mm']
        return (1000*x+math.cos(yaw)*fwd-math.sin(yaw)*p['left_mm'],
                1000*y+math.sin(yaw)*fwd+math.cos(yaw)*p['left_mm'])
    zones=set(map(tuple,side['used']))
    patch=[p for p in side['cells'] if (p['row'],p['col']) in zones]
    l,t,r,b=current['box']
    hits=[p for p in current['cells'] if p['kind']=='hit' and
          l+.05*(r-l)<=p['u']/(current['width']-1)<=r-.05*(r-l) and
          t+.05*(b-t)<=p['v']/(current['height']-1)<=b-.12*(b-t) and
          p.get('local_ground_height_mm',0)>2*current['local_ground']['band_mm']]
    if not hits or not all(any(math.dist(world_xy(p,current),world_xy(q,side))<=30 and
                               abs(p['local_ground_height_mm']-q['local_ground_height_mm'])<=35
                               for q in patch) for p in hits):
        return None
    gap=median(p['front_mm'] for p in hits)
    contact=floor_contact(current)
    if gap<=10*(goal_cm+12) or contact is None or abs(contact[0]-gap)>30:
        return None
    association=dict(current['association'],method='forward_hit_on_acquired_column',
                     source_rgb=side['camera_sequence'],source_tof=side['tof_sequence'],source_cells=side['used'])
    return dict(current,association=association,used=[[p['row'],p['col']] for p in hits],distance_mm=round(gap,2),
                face_lateral_cm=max(abs(p['left_mm']) for p in hits)/10,
                message=f'回正後影格 #{current["camera_sequence"]} 的新 ToF 命中側看 #{side["camera_sequence"]} 已量得的物面，前緣距離 {gap/10:.2f} cm')
