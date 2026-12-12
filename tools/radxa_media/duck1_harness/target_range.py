"""Stationary RGB/ToF measurements from Duck 1's existing paired-frame service."""
import asyncio
import base64
import json
from itertools import combinations
import math
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import time
from urllib.parse import urlsplit

import aiohttp

from .motion_limits import clearance_matches_face, face_lateral_cm
from .preflight import finite

MEDIA = Path(__file__).resolve().parents[1]
MAX_SKEW_MS = 100
CAPTURE_WINDOW_S = 16
SPARSE_PROBE_BUDGET_S = 4.


class UnstableExposure(ValueError):
    """No stationary exposure after bounded retries at this viewing angle."""


class RangeStreamUnavailable(ValueError):
    def __init__(self, reason, evidence):
        super().__init__(reason)
        self.evidence = evidence


class ProbeBoxLost(ValueError):
    """A depth-only follow-up cannot inherit the visual identity."""


class NoTargetInFrame(ValueError):
    """Archive the actual stationary image when its target or depth is inconclusive."""

    def __init__(self,reason,result):
        self.result=result
        super().__init__(reason)


class UnconfirmedRange(ValueError):
    def __init__(self,result):
        self.result=result
        a=result['association']
        detail=f"框內 {a['in_box']} 格，其中 {a['in_box_hits']} 格標為障礙，ToF 尚未確認目標表面"
        box=result.get('box')
        if box and result.get('cells') and a['in_box'] and not a['in_box_hits']:
            l,t,r,b=box
            points=[p for p in result['cells'] if p.get('front_mm',0)>0 and
                    l<=p['u']/(result['width']-1)<=r and t<=p['v']/(result['height']-1)<=b]
            if points and all(p['kind']=='floor' and p['v']/(result['height']-1)>=b-.2*(b-t) for p in points):
                detail+='；只有框底附近的地面回波，物件中央沒有可採用的測點'
        if 'within_local_floor_band' in a:
            detail+=f"；{a['within_local_floor_band']} 格落在局部地面誤差帶，{a['above_local_floor_band']} 格高於誤差帶"
        nav=result.get('navigation_at_capture') or {}
        if finite(nav.get('front_cm')):
            permission='允許前進' if nav.get('forward_allowed') else '限制前進'
            detail+=f"。板端{permission}，淨空 {nav['front_cm']:.2f} cm"
        super().__init__('影像已辨認目標。'+detail)


def same_stationary_target(first,second):
    return abs(second['distance_mm']-first['distance_mm'])<=30 and same_stationary_view(first,second)


def same_stationary_view(first,second):
    if second['camera_sequence']<=first['camera_sequence'] or second['tof_sequence']<=first['tof_sequence']:return False
    p,q=first['range_pose'],second['range_pose']
    if (math.dist(p[:2],q[:2])>.01 or abs(math.remainder(p[2]-q[2],2*math.pi))>.035
            or max(abs(a-b) for a,b in zip(first['range_head'],second['range_head']))>.035):return False
    a,b=first['box'],second['box']
    overlap=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    union=(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-overlap
    return overlap>=.5*union


def witness_surface(sample,reference):
    """Re-measure the previously segmented zones in a second stationary exposure."""
    if not (sample.get('verified_sensor_pair') and reference.get('verified_sensor_pair')
            and sample.get('observation',{}).get('found') and reference.get('used')):
        return None
    selected={tuple(key) for key in reference['used']}
    reference_cells={(p['row'],p['col']):p for p in reference['cells'] if (p['row'],p['col']) in selected}
    left,top,right,bottom=sample['box']
    matching={}
    inside=[]
    for p in sample['cells']:
        if not (finite(p.get('front_mm')) and p['front_mm']>0
                and left<=p['u']/(sample['width']-1)<=right and top<=p['v']/(sample['height']-1)<=bottom):
            continue
        inside.append(p)
        key=p['row'],p['col']
        ref=reference_cells.get(key)
        if ref and abs(p['front_mm']-ref['front_mm'])<=30 and abs(p['tof_mm']-ref['tof_mm'])<=30:
            matching[key]=p
    if (len(matching)*2<=len(selected)
            or not any({(r+1,c),(r,c+1),(r+1,c+1)}<=matching.keys() for r,c in matching)):
        return None
    used=list(matching.values())
    # Confirm the measured patch against its own previous zones. A larger RGB
    # box can include coplanar returns or distant background outside that patch.
    # A separate, coherent nearer surface makes a sparse confirmation ambiguous.
    axial=statistics.median(p['tof_mm'] for p in used)
    front=statistics.median(p['front_mm'] for p in used)
    closer={(p['row'],p['col']):p for p in inside
            if (p['row'],p['col']) not in matching and p['tof_mm']<axial-45 and p['front_mm']<front-45}
    if any(len(group)>=2 for group in surface_groups(closer,check_axial=True)):
        return None
    return dict(sample,used=[list(key) for key in matching],face_lateral_cm=face_lateral_cm(used),
                association=dict(sample['association'],method='same_zones_in_second_exposure',
                                 matched_zones=len(used),reference_zones=len(selected)),
                distance_mm=round(front,1))


def fit_upright_plane(points,*,oblique=False):
    """Fit a spatially resolved upright surface in gravity-aligned coordinates."""
    import numpy as np
    if not all(finite(p.get(k)) for p in points for k in ('front_mm','left_mm','trunk_z_m')):
        return None
    xyz=np.array([[p['front_mm'],p['left_mm'],1000*p['trunk_z_m']] for p in points])
    centre=xyz.mean(axis=0)
    centred=xyz-centre
    _,axes,normals=np.linalg.svd(centred,full_matrices=False)
    residual=float(np.max(np.abs(centred@normals[-1])))
    upright=abs(normals[-1,2])<=math.sqrt(.5) if oblique else abs(normals[-1,0])>=math.sqrt(.5)
    if axes[1]<20 or not upright or residual>12:return None
    return centre,normals[-1],residual


def upright_plane_residual(points,*,oblique=False):
    fit=fit_upright_plane(points,oblique=oblique)
    return None if fit is None else fit[2]


def local_ground(cells,box,width,height):
    """Fit the visible support surface outside the object in gravity-aligned mm."""
    import numpy as np
    l,t,r,b=box
    def outside(p):
        return not (l<=p['u']/(width-1)<=r and t<=p['v']/(height-1)<=b)
    measured=[p for p in cells if all(finite(p.get(k)) for k in
              ('front_mm','left_mm','projected_floor_height_mm'))]
    anchors=[p for p in measured if p['kind']=='floor' and outside(p)
             and abs(p['projected_floor_height_mm'])<=60]
    if len(anchors)<6:return None
    xyz=np.array([[p['front_mm'],p['left_mm'],p['projected_floor_height_mm']] for p in anchors])
    xy,z=xyz[:,:2],xyz[:,2]
    design=np.column_stack((xy,np.ones(len(xy))))
    level=np.median(z)
    mask=abs(z-level)<=max(12.,2.5*np.median(abs(z-level)))
    for _ in range(3):
        region=xy[mask]
        if len(region)<6 or np.linalg.svd(region-region.mean(axis=0),compute_uv=False)[1]<40:return None
        plane=np.linalg.lstsq(design[mask],z[mask],rcond=None)[0]
        if np.hypot(*plane[:2])>math.tan(math.radians(15)):return None
        errors=z-design@plane
        band=max(8.,3.*1.4826*np.median(abs(errors[mask])))
        if band>25:return None
        keep=abs(errors)<=band
        if np.array_equal(keep,mask):break
        mask=keep
    else:return None
    if mask.sum()*2<=len(anchors):return None
    for p in measured:
        height=p['projected_floor_height_mm']-(plane[0]*p['front_mm']+plane[1]*p['left_mm']+plane[2])
        p['local_ground_height_mm']=round(float(height),1)
        p['on_local_ground']=bool(abs(height)<=band)
    return dict(support=int(mask.sum()),band_mm=round(float(band),2),
                slope=list(map(float,plane[:2])),offset_mm=float(plane[2]),
                anchor_zones=[[p['row'],p['col']] for p,ok in zip(anchors,mask) if ok])


def repeat_above_ground(first,latest):
    """Accept a spatially resolved upright patch only when its zones recur in fresh depth."""
    if not all(s.get('local_ground') and s.get('verified_sensor_pair') and s.get('observation',{}).get('found')
               for s in (first,latest)):return None,None
    if not same_stationary_view(first,latest):return None,None
    for source,other in ((first,latest),(latest,first)):
        model=source.get('local_ground')
        l,t,r,b=source['box']
        elevated={(p['row'],p['col']):p for p in source['cells']
                  if finite(p.get('local_ground_height_mm')) and p['local_ground_height_mm']>model['band_mm']
                  and l<=p['u']/(source['width']-1)<=r and t<=p['v']/(source['height']-1)<=b}
        groups=[g for g in surface_groups(elevated,check_axial=True) if len(g)>=4]
        if len(groups)!=1:continue
        patch=groups[0]
        if 2*len(patch)<=len(elevated):continue
        if upright_plane_residual(patch,oblique=True) is None:continue
        anchor=dict(source,used=[[p['row'],p['col']] for p in patch],
                    distance_mm=statistics.median(p['front_mm'] for p in patch),
                    face_lateral_cm=face_lateral_cm(patch),
                    association=dict(source['association'],method='repeated_above_ground'))
        repeat=witness_surface(other,anchor)
        if repeat:
            zones={tuple(rc) for rc in repeat['used']}
            if any(p.get('local_ground_height_mm',0)<=other['local_ground']['band_mm']
                   for p in other['cells'] if (p['row'],p['col']) in zones):continue
            repeat['association']['method']='repeated_above_ground'
            return (anchor,repeat) if source is first else (repeat,anchor)
    return None,None


def angled_face_zones(sample):
    """Grow a measured 2x2 face along its plane, including when axial depth changes across it."""
    import numpy as np
    floor=sample.get('local_ground')
    if not floor or not sample.get('verified_sensor_pair') or not sample.get('observation',{}).get('found'):
        return set()
    l,t,r,b=sample['box']
    points={(p['row'],p['col']):p for p in sample['cells']
            if p.get('local_ground_height_mm',0)>floor['band_mm']
            and l<=p['u']/(sample['width']-1)<=r and t<=p['v']/(sample['height']-1)<=b}
    support=set()
    for row,col in points:
        seed={(row,col),(row+1,col),(row,col+1),(row+1,col+1)}
        if not seed<=points.keys():continue
        plane=fit_upright_plane([points[k] for k in sorted(seed)],oblique=True)
        if plane is None:continue
        centre,normal,_=plane
        eligible={k for k,p in points.items() if abs(np.dot(
                  [p['front_mm'],p['left_mm'],1000*p['trunk_z_m']]-centre,normal))<=12}
        patch=set(seed)
        pending=list(seed)
        while pending:
            i,j=pending.pop()
            adjacent=({(i-1,j),(i+1,j),(i,j-1),(i,j+1)} & eligible)-patch
            patch.update(adjacent)
            pending.extend(adjacent)
        if len(patch)*3<2*len(points) or fit_upright_plane([points[k] for k in sorted(patch)],oblique=True) is None:
            continue
        support.add(frozenset(patch))
    # When two distinct faces have equal support, neither is an independently resolved target.
    ranked=sorted(support,key=len,reverse=True)
    return ranked[0] if ranked and (len(ranked)==1 or len(ranked[0])>len(ranked[1])) else set()


def repeated_angled_face(first,latest):
    zones=angled_face_zones(first)
    if not zones or zones!=angled_face_zones(latest) or not same_stationary_view(first,latest):return None,None
    keys=[list(k) for k in sorted(zones)]
    a=witness_surface(first,dict(latest,used=keys))
    b=witness_surface(latest,dict(first,used=keys))
    if not a or not b or set(map(tuple,a['used']))!=zones or set(map(tuple,b['used']))!=zones:return None,None
    for sample in (a,b):
        sample['association']['method']='repeated_angled_face'
    return a,b


def navigation_supported_patch(sample):
    """Find a central upright patch meeting the nearer floor at the visual silhouette."""
    nav=sample.get('navigation_at_capture') or {}
    if (not sample.get('verified_sensor_pair') or not sample.get('observation',{}).get('found')
            or nav.get('forward_allowed') is not True or type(nav.get('frame_id')) is not int):
        return None
    left,top,right,bottom=sample['box']
    w,h=sample['width']-1,sample['height']-1
    margin_x,margin_y=.08*(right-left),.08*(bottom-top)
    grid={(p['row'],p['col']):p for p in sample['cells'] if finite(p.get('front_mm')) and p['front_mm']>0}
    core={k:p for k,p in grid.items() if left+margin_x<=p['u']/w<=right-margin_x
          and top+margin_y<=p['v']/h<=bottom-margin_y}
    supported={}
    for (r,c),lower in core.items():
        upper=core.get((r-1,c))
        ground=grid.get((r+1,c))
        if not upper or not ground or ground['kind']!='floor' or not floor_at_box_edge(lower,ground,bottom*h):
            continue
        if not all(finite(p.get(k)) for p in (upper,lower) for k in ('trunk_z_m','navigation_gap_mm')):
            continue
        height_mm=1000*(upper['trunk_z_m']-lower['trunk_z_m'])
        if (height_mm<=abs(upper['front_mm']-lower['front_mm']) or abs(upper['tof_mm']-lower['tof_mm'])>30
                or lower['tof_mm']-ground['tof_mm']<45):
            continue
        supported[r-1,c]=upper
        supported[r,c]=lower
    for group in surface_groups(supported,check_axial=True):
        if len(group)<4 or 2*len(group)<=len(core):
            continue
        residual=None
        if not compact_depth(group):
            # A tilted face can be flat while its individual forward distances
            # span more than the constant-depth tolerance. Fit all linked rays.
            residual=upright_plane_residual(group)
            if residual is None:continue
        gaps=[p['navigation_gap_mm']/10 for p in group]
        if not clearance_matches_face(nav.get('front_cm'),statistics.median(gaps),min(gaps)):
            continue
        # Reuse the same connected-nearer-surface and 2x2 coverage checks as a second exposure.
        patch=witness_surface(sample,dict(sample,used=[[p['row'],p['col']] for p in group]))
        if patch:
            patch['association'].update(method='navigation_supported_face',navigation_frame=nav['frame_id'],
                                        navigation_front_cm=nav['front_cm'],central_zones=len(core))
            if residual is not None:patch['association']['plane_max_residual_mm']=round(residual,1)
            return patch
    return None


def single_face_row(sample):
    """Measure only the inner row of a small visual target. Edge rays supply context."""
    if not sample.get('verified_sensor_pair') or not sample.get('observation',{}).get('found'):
        return None
    w,h=sample['width']-1,sample['height']-1
    left,top,right,bottom=[v*(h if i%2 else w) for i,v in enumerate(sample['box'])]
    mx,my=.08*(right-left),.08*(bottom-top)
    grid={(p['row'],p['col']):p for p in sample['cells']
          if finite(p.get('front_mm')) and p['front_mm']>0 and finite(p.get('left_mm'))}
    face=sorted((p for p in grid.values() if left+mx<=p['u']<=right-mx and top+my<=p['v']<=bottom-my),
                key=lambda p:p['col'])
    if (len(face)<2 or len({p['row'] for p in face})!=1
            or face[-1]['col']-face[0]['col']+1!=len(face) or not compact_depth(face)):
        return None
    row=face[0]['row']
    rim_cols=[]
    for p in face:
        col=p['col']
        rim=grid.get((row-1,col))
        if not rim:return None
        pitch=p['v']-rim['v']
        if pitch<=0 or not 0<=top-rim['v']<=.5*pitch:return None
        # A zone centred on the bottom edge mixes ground and face. The first
        # fully exterior zone below it must actually measure nearer ground.
        ground=next((q for r in (row+1,row+2) if (q:=grid.get((r,col)))
                     and .5*pitch<=q['v']-bottom<=1.5*pitch),None)
        if not ground or ground['kind']!='floor' or p['tof_mm']-ground['tof_mm']<45:return None
        if (rim['kind']=='hit' and abs(rim['tof_mm']-p['tof_mm'])<=30
                and abs(rim['front_mm']-p['front_mm'])<=45
                and all(finite(q.get('trunk_z_m')) for q in (rim,p))
                and 1000*(rim['trunk_z_m']-p['trunk_z_m'])>abs(rim['front_mm']-p['front_mm'])):
            rim_cols.append(col)
    if not rim_cols:return None
    # A plain wall could also produce an upright depth strip. Look for a depth
    # step past a side of the detected silhouette on the same or overlapping row.
    spacing=(face[-1]['u']-face[0]['u'])/(len(face)-1)
    axial=statistics.median(p['tof_mm'] for p in face)
    front=statistics.median(p['front_mm'] for p in face)
    if not any(q['row'] in (row-1,row) and .5*spacing<=max(left-q['u'],q['u']-right)<=1.5*spacing
               and q['tof_mm']>=axial+60 and q['front_mm']>=front+60 for q in grid.values()):
        return None
    keys=[[row,p['col']] for p in face]
    lateral=[p['left_mm'] for p in face]
    return dict(sample,used=keys,distance_mm=round(front,1),face_lateral_cm=max(0,min(lateral),-max(lateral))/10,
                association=dict(sample['association'],method='repeated_face_row',rim_columns=rim_cols,
                                 raw_median_mm=axial))


def repeated_face_row(first,latest):
    if not first.get('verified_sensor_pair') or not latest.get('verified_sensor_pair') or not same_stationary_view(first,latest):
        return None,None
    a,b=single_face_row(first),single_face_row(latest)
    if not a or not b or a['used']!=b['used']:return None,None
    witnessed=set(a['association']['rim_columns']) | set(b['association']['rim_columns'])
    if any(col not in witnessed for _,col in b['used']):return None,None
    keys=set(map(tuple,b['used']))
    prior={(p['row'],p['col']):p for p in a['cells'] if (p['row'],p['col']) in keys}
    for p in b['cells']:
        key=p['row'],p['col']
        if key in prior and any(abs(p[k]-prior[key][k])>30 for k in ('front_mm','tof_mm')):
            return None,None
    return a,b


def repeated_navigation_surface(first,latest):
    navs=[p.get('navigation_at_capture') or {} for p in (first,latest)]
    if (any(n.get('forward_allowed') is not True or type(n.get('frame_id')) is not int for n in navs)
            or navs[1]['frame_id']<=navs[0]['frame_id'] or not same_stationary_view(first,latest)):
        return None,None
    for source,other in ((first,latest),(latest,first)):
        anchor=navigation_supported_patch(source)
        if not anchor:continue
        # The floor immediately below the silhouette can drop out in one image.
        # Re-measure the upright patch itself on independent rays at the same pose.
        repeat=witness_surface(other,anchor)
        if not repeat:continue
        nav=other['navigation_at_capture']
        selected=set(map(tuple,repeat['used']))
        l,t,r,b=other['box']
        core=[p for p in other['cells'] if finite(p.get('front_mm')) and p['front_mm']>0
              and l+.08*(r-l)<=p['u']/(other['width']-1)<=r-.08*(r-l)
              and t+.08*(b-t)<=p['v']/(other['height']-1)<=b-.08*(b-t)]
        gaps=[p['navigation_gap_mm']/10 for p in core if (p['row'],p['col']) in selected
              and finite(p.get('navigation_gap_mm'))]
        if (len(gaps)!=len(selected) or len(gaps)*2<=len(core)
                or not clearance_matches_face(nav.get('front_cm'),statistics.median(gaps),min(gaps))):
            continue
        anchor['association'].update(method='repeated_navigation_surface',floor_edge_witness=True)
        repeat['association'].update(method='repeated_navigation_surface',floor_edge_witness=False,
                                     central_zones=len(core),navigation_frame=nav['frame_id'],navigation_front_cm=nav['front_cm'])
        return (anchor,repeat) if source is first else (repeat,anchor)
    return None,None


def interior_hit(result):
    if not result.get('verified_sensor_pair') or not result.get('box'):return False
    l,t,r,b=result['box']
    return any(p.get('kind')=='hit' and p.get('front_mm',0)>0 and not p.get('on_local_ground')
               and l+.05*(r-l)<=p['u']/(result['width']-1)<=r-.05*(r-l)
               and t+.05*(b-t)<=p['v']/(result['height']-1)<=b-.05*(b-t)
               for p in result.get('cells',[]))


async def verified_range(observe,record,*,probe=None,acquisition_goal_cm=None,side_reference=None,cup_floor_probe=False):
    candidates=[]
    needs_pair=False
    deadline=None
    for attempt in range(1,7 if probe else 4):
        if attempt==4:
            if not any(interior_hit(c) for c in candidates):break
            deadline=asyncio.get_running_loop().time()+SPARSE_PROBE_BUDGET_S
        try:
            if deadline is None:result=await observe(attempt)
            else:
                if asyncio.get_running_loop().time()>=deadline:break
                try:
                    async with asyncio.timeout_at(deadline):
                        result=await probe(attempt)
                except (ProbeBoxLost,TimeoutError):break
                if not same_stationary_view(candidates[-1],result):break
        except UnconfirmedRange as exc:
            if deadline is not None and not same_stationary_view(candidates[-1],exc.result):break
            result=last_result=exc.result
            if side_reference is not None:
                from .upright_range import forward_witness
                measured=forward_witness(side_reference,result,acquisition_goal_cm)
                if measured is not None:return measured
            reason=str(exc)
            receipt={k:exc.result[k] for k in ('frame','camera_sequence','tof_sequence','association','distance_mm')}
        else:
            last_result=result
            needs_pair |= result['association']['method'] in ('connected_face','measured_plane')
            if not needs_pair:return result
            reason='目標表面深度需以另一組影格確認' if not candidates else '本次與先前的姿態、目標框、影格或深度不一致'
            receipt=result
        for prior in reversed(candidates):
            first,latest=prior,result
            if first['distance_mm'] is None and latest['distance_mm'] is None:
                first,latest=repeated_navigation_surface(first,latest)
                if first is None:
                    first,latest=repeated_measured_plane(prior,result)
                if first is None:
                    first,latest=repeated_face_row(prior,result)
                if first is None:
                    first,latest=repeat_above_ground(prior,result)
                if first is None:
                    first,latest=repeated_angled_face(prior,result)
                if first is None and acquisition_goal_cm is not None:
                    from .upright_range import vertical_surface
                    surface=vertical_surface(prior,result,acquisition_goal_cm)
                    if surface is not None:return surface
            elif first['distance_mm'] is None:first=witness_surface(first,latest)
            elif latest['distance_mm'] is None:latest=witness_surface(latest,first)
            if first and latest and same_stationary_target(first,latest):
                latest['confirmed_by']={k:first[k] for k in ('frame','camera_sequence','tof_sequence','distance_mm','association')}
                latest['message']=(f'影格 {first["camera_sequence"]} 與 {latest["camera_sequence"]} 量得機身前緣到目標的距離'
                                   f'分別為 {first["distance_mm"]/10:.2f}、{latest["distance_mm"]/10:.2f} cm')
                witness=next((row['association'] for row in (first,latest)
                              if row['association'].get('method')=='same_zones_in_second_exposure'),None)
                if witness:
                    latest['message']+=f'，原量測區 {witness["matched_zones"]}/{witness["reference_zones"]} 格重現'
                if latest['association'].get('method')=='repeated_navigation_surface':
                    a=latest['association']
                    latest['message']+=f'，兩張中央 {a["matched_zones"]}/{a["central_zones"]} 格吻合，板端淨空 {a["navigation_front_cm"]:.2f} cm'
                if latest['association'].get('method')=='repeated_face_row':
                    latest['message']+=f'，兩張目標框內同一排 {len(latest["used"])} 格重現，上緣與地面深度交界吻合'
                if latest['association'].get('method')=='repeated_measured_plane':
                    matching=next(p['association']['matched_zones'] for p in (first,latest) if 'matched_zones' in p['association'])
                    latest['message']+=f'，框內斜面有 {matching} 格在另一張重現，已核對上方背景與下方地面'
                if latest['association'].get('method')=='repeated_angled_face':
                    latest['message']+=f'，兩張各自確認同一組 {len(latest["used"])} 格離地立面'
                return latest
        candidates.append(result)
        extra=probe and any(interior_hit(c) for c in candidates)
        next_action='原地補拍' if attempt<3 else '沿用目標框連拍核對表面' if extra and attempt<6 else '停止測距'
        record(f'第 {attempt} 次：{reason}。'+next_action,receipt)
    # Report independent failed exposures so the outer recovery does not repeat
    # the same stationary three-frame check at this gaze.
    if (all(r.get('distance_mm') is None and r.get('verified_sensor_pair')
            and r.get('observation',{}).get('found') and r.get('range_pose') and r.get('range_head')
            and r.get('box') for r in candidates)
            and all(same_stationary_view(first,second) for first,second in combinations(candidates,2))):
        last_result=dict(last_result,range_miss_pairs=[[r['camera_sequence'],r['tof_sequence']] for r in candidates])
    distances=[f'{row["distance_mm"]/10:.2f} cm（影格 {row["camera_sequence"]}）'
               for row in candidates if row['distance_mm'] is not None]
    detail='；曾量到 '+ '、'.join(distances)+'，其餘證據不足以複核' if distances else ''
    if cup_floor_probe and all(c.get('distance_mm') is None for c in candidates):
        from .upright_range import probe_floor_evidence
        hint=probe_floor_evidence(candidates,acquisition_goal_cm)
        if hint:last_result=dict(last_result,cup_probe_floor=hint)
    raise NoTargetInFrame(f'原地量測 {len(candidates)} 次仍無法確認目標距離：{reason}{detail}',last_result)


async def posture(duck):
    async with duck.http.get(duck.base+'/api/status', allow_redirects=False) as response:
        response.raise_for_status()
        status=await response.json()
        data=status['autod']
    obstacle = data['navigation']['obstacle']
    diag = data['telemetry_diagnostic']
    safety = diag['safety']
    head, gravity = obstacle.get('measured_head'), safety.get('gravity')
    front = obstacle.get('front_extent_m')
    odom=data['navigation'].get('pose')
    if (not finite(diag.get('age_s')) or not 0 <= diag['age_s'] <= .3 or diag.get('policy') != 'stand'
            or not finite(obstacle.get('assessment_age_s')) or not 0<=obstacle['assessment_age_s']<=.3
            or not isinstance(odom,list) or len(odom)!=3 or not all(finite(v) for v in odom)
            or safety.get('fallen') is not False or safety.get('limp') is not False
            or not isinstance(head,list) or len(head)!=4 or not isinstance(gravity,list) or len(gravity)!=3
            or not all(finite(v) for v in head+gravity) or not .8 < math.hypot(*gravity) < 1.2
            or obstacle.get('distance_reference')!='model_front' or not finite(front) or not 0 < front < .3
            or obstacle.get('floor_profile')!=duck.profile or not obstacle.get('official_model')):
        raise ValueError('缺少所選實機的穩定站姿、實測頭部關節或機身前緣設定')
    from .preflight import inspect_status
    gate=inspect_status(status,duck.profile)
    # navigation.pose contains x, y, yaw. Take trunk Z from fresh standing
    # robot telemetry, as the board's navigation projector does.
    trunk_height=None
    sample=getattr(duck,'telemetry',None)
    if isinstance(sample,dict) and sample.get('policy')=='stand' and 0<=time.monotonic()-duck.received<=.3:
        position=(sample.get('odom') or {}).get('position')
        if isinstance(position,(tuple,list)) and len(position)==3 and finite(position[2]) and position[2]>.02:
            trunk_height=position[2]
    return dict(head=head,gravity=gravity,odom=odom,front_m=front,calibration=obstacle['calibration'],trunk_height_m=trunk_height,
                navigation_at_capture={k:gate[k] for k in ('frame_id','front_cm','forward_allowed','turn_allowed','stop_m','board_reason')},
                occluded=obstacle['body_occlusion']['cells'],received_unix_s=time.time())


async def raw_range_diagnostic(duck,seq):
    """Keep the matching pre-filter grid on a failed target's next exposure."""
    host=urlsplit(duck.rgbd or duck.base).hostname
    try:
        async with asyncio.timeout(.45):
            async with duck.http.get(f'http://{host}:8093/api/diagnostics',allow_redirects=False) as reply:
                reply.raise_for_status()
                data=await reply.json()
        history=data['obstacle'].get('raw_history') or []
        for f in history:
            if f.get('seq')==seq and all(len(f.get(k) or [])==64 for k in ('distance_mm','status')):
                return {k:f[k] for k in ('seq','distance_mm','status','nb_target_detected') if k in f}
    except (TimeoutError,OSError,aiohttp.ClientError,ValueError,KeyError,TypeError):
        pass
    return dict(seq=seq,unavailable=True)


async def capture(duck,on_reject=None):
    from .devices import configured
    from .approach_sensors import current
    origin = duck.rgbd or configured()['duck1']['rgbd']
    headers={'Origin':origin,'X-Duck-Camera':'1','X-Duck-Observation':'mission'}
    session=current(duck)
    if session is not None:
        headers['X-Duck-Lease']=session.owner
    async def packet(operation):
        async with duck.http.post(origin+'/native/rgbd/'+operation,json={},allow_redirects=False,
                                  headers=headers,
                                  timeout=aiohttp.ClientTimeout(total=8)) as response:
            response.raise_for_status()
            return await response.json()
    before = await posture(duck)
    current = await packet('start')
    first = None
    rejected=0
    restarts=0
    last_rgb=last_depth=last_skew=None
    observed_depth_restarts=0
    deadline = time.monotonic()+CAPTURE_WINDOW_S
    while time.monotonic()<deadline:
        source=current.get('depth_source') or {}
        if current.get('seq') is not None:last_rgb=current['seq']
        if source.get('seq') is not None:last_depth=source['seq']
        if current.get('tof_seq') is not None:last_depth=current['tof_seq']
        if finite(current.get('skew_ms')):last_skew=current['skew_ms']
        if current.get('depth_restarts',0)>observed_depth_restarts:
            observed_depth_restarts=current['depth_restarts']
            first=None
            before=await posture(duck)
            if on_reject:
                on_reject(dict(recovery='reconnect_depth',attempt=observed_depth_restarts,
                               last_end=source.get('last_end'),
                               message='已重新訂閱 ToF，保持站姿，等待新影格'))
        # Poll renews a running worker but cannot start a stopped one. A new
        # worker needs a new posture bracket and two advancing sensor sequences.
        if current.get('running') is False:
            cause=current.get('error') or current.get('message') or '融合取像未執行'
            if restarts>=2:
                raise ValueError(f'融合取像重啟 {restarts} 次後仍停止：{cause}')
            restarts+=1
            if on_reject:
                on_reject(dict(recovery='restart_fusion',attempt=restarts,cause=cause,
                               message=f'融合取像已停止，保持站姿重新啟動（第 {restarts} 次）'))
            before=await posture(duck)
            first=None
            current=await packet('start')
            continue
        if (current.get('fresh') and current.get('paired') and finite(current.get('age_s')) and 0<=current['age_s']<=.5
                and finite(current.get('skew_ms')) and 0<=current['skew_ms']<=MAX_SKEW_MS
                and type(current.get('seq')) is int and type(current.get('tof_seq')) is int):
            sequence = current['seq'],current['tof_seq']
            if first is None:
                first=sequence
            elif sequence[0]>first[0] and sequence[1]>first[1] and current.get('points'):
                after = await posture(duck)
                yaw_change=after['odom'][2]-before['odom'][2]
                changes=dict(head_rad=max(abs(a-b) for a,b in zip(before['head'],after['head'])),
                             gravity_delta=math.dist(before['gravity'],after['gravity']),
                             position_m=math.dist(before['odom'][:2],after['odom'][:2]),
                             yaw_rad=abs(math.atan2(math.sin(yaw_change),math.cos(yaw_change))),
                             front_m=abs(before['front_m']-after['front_m']))
                limits=dict(head_rad=.035,gravity_delta=.04,position_m=.01,yaw_rad=.035,front_m=.003)
                exceeded=[k for k in changes if changes[k]>limits[k]]
                if not exceeded:
                    jpeg=base64.b64decode(current.pop('rgb_jpeg_b64'),validate=True)
                    current.pop('overlay_jpeg_b64',None)
                    current['posture_before'],current['posture_after']=before,after
                    current['fusion_restarts']=restarts
                    return jpeg,current
                rejected+=1
                if on_reject:
                    on_reject(dict(attempt=rejected,camera_sequence=sequence[0],tof_sequence=sequence[1],
                                   delta=changes,limits=limits,exceeded=exceeded,
                                   message='取像期間姿態改變，捨棄這組影格'))
                if rejected>=3:raise UnstableExposure(f'此視角取像姿態不穩，已捨棄 {rejected} 組影格')
                # Stay at this view. Require a new camera AND depth sequence
                # bracketed by the next two stationary posture readings.
                before,first=after,None
        await asyncio.sleep(.12)
        current = await packet('poll')
    if last_rgb is not None and last_depth is None:
        reason='相機已有影像，等候期間未收到可配對的 ToF 深度影格'
    elif last_skew is not None and last_skew>MAX_SKEW_MS:
        reason=f'兩路資料已收到，最近配對時間差 {last_skew:.1f} ms，超過 {MAX_SKEW_MS:g} ms'
    else:
        reason='尚未取得兩組更新且含有效投影的 RGB／ToF 量測'
    evidence=dict(last_rgb=last_rgb,last_depth=last_depth,last_skew_ms=last_skew,max_skew_ms=MAX_SKEW_MS,
                  wait_budget_s=CAPTURE_WINDOW_S,depth_restarts=observed_depth_restarts,
                  fusion_restarts=restarts,depth_source=current.get('depth_source'),stream=current.get('stream'))
    evidence['navigation_before'] = before.get('navigation_at_capture')
    if callable(getattr(duck,'status',None)):
        try:
            board=await asyncio.wait_for(duck.status(),.7)
            evidence['navigation_after']={k:board.get(k) for k in ('frame_id','sensor_age_s','front_cm','board_reason')}
        except (TimeoutError,OSError,aiohttp.ClientError,ValueError) as error:
            evidence['navigation_read_error']=type(error).__name__
    board_before=(evidence['navigation_before'] or {}).get('frame_id')
    board_after=(evidence.get('navigation_after') or {}).get('frame_id')
    if isinstance(board_before,int) and isinstance(board_after,int):
        reason+=f'。板端導航 ToF #{board_before} → #{board_after}'
    raise RangeStreamUnavailable(f'{reason}（最後 RGB {last_rgb}，ToF {last_depth}，深度重訂閱 {observed_depth_restarts} 次）',evidence)


def background_view(result,*,history=None):
    """Keep measured background rays spatially outside the selected object's RGB box."""
    if not result.get('verified_sensor_pair') or abs(result['skew_ms'])>MAX_SKEW_MS:
        return None
    used=set(map(tuple,result['used']))
    if len(used)<3:return None
    cells=result['cells']
    ranges=[c['tof_mm'] for c in cells if (c['row'],c['col']) in used]
    face=statistics.median(ranges)
    spread=statistics.median(abs(mm-face) for mm in ranges)
    if not 100<=face<=1500:return None
    l,t,r,b=result['box']
    background=[0]*64
    for c in cells:
        x,y=c['u']/(result['width']-1),c['v']/(result['height']-1)
        if (0<=x<=1 and 0<=y<=1 and not (l-.025<=x<=r+.025 and t-.025<=y<=b+.025)
                and c['kind'] in ('hit','floor') and face+60<c['tof_mm']<=4000):
            background[8*c['row']+c['col']]=c['tof_mm']
    # A corrupted zone can be absent from the paired RGB projection. Bracket its
    # direction only between two measured background pixels on the same side.
    measured=list(background)
    uv={8*c['row']+c['col']:(c['u']/(result['width']-1),c['v']/(result['height']-1)) for c in cells}
    if history is not None:
        # A clipped peripheral ray can alternate between a full background measurement
        # and a near echo. Retain only a directly observed background in the same view.
        # The board still requires current neighboring rays and live range evidence.
        pose,head=result['range_pose'],result['range_head']
        now=time.monotonic()
        seq=result['tof_sequence']
        if any(seq<=entry[0] for entry in history.values()):
            history.clear()
        for i,entry in list(history.items()):
            seen,at,old_pose,old_head,old_uv,mm=entry
            if (now-at>60 or math.dist(pose[:2],old_pose[:2])>.018
                    or abs(math.remainder(pose[2]-old_pose[2],2*math.pi))>.06
                    or max(abs(a-b) for a,b in zip(head,old_head))>.075):
                del history[i]
                continue
            if measured[i] or i not in uv or (i//8,i%8) in used or mm<=face+60:continue
            x,y=uv[i]
            ox,oy=old_uv
            if (max(x,ox)<l-.04 or min(x,ox)>r+.04 or max(y,oy)<t-.04 or min(y,oy)>b+.04):
                background[i]=mm
        for i,mm in enumerate(measured):
            if mm:history[i]=(seq,now,tuple(pose),tuple(head),uv[i],mm)
    for i in range(64):
        if measured[i] or (i//8,i%8) in used:continue
        for a,b_ in ((i-1,i+1),(i-8,i+8)):
            if a<0 or b_>=64 or (b_-a==2 and a//8!=b_//8):continue
            if not measured[a] or not measured[b_] or abs(measured[a]-measured[b_])>.24*min(measured[a],measured[b_]):continue
            x1,y1=uv[a];x2,y2=uv[b_]
            if max(x1,x2)<l-.04 or min(x1,x2)>r+.04 or max(y1,y2)<t-.04 or min(y1,y2)>b+.04:
                background[i]=(measured[a]+measured[b_])/2
                break
    if not any(background) and len(used)<4:return None
    review=(result.get('observation') or {}).get('corridor')
    evidence=review.get('evidence') if isinstance(review,dict) else None
    state=review.get('state') if isinstance(evidence,str) and evidence.strip() else None
    return dict(seq=result['tof_sequence'],face_mm=face,face_margin_mm=max(18.,4*spread),pose=result['range_pose'],
                head=result['range_head'],background=background,surface_zones=sorted(8*r+c for r,c in used),
                rgb_corridor=state if state in ('clear','obstructed') else 'unknown')


def body_points(packet, *, head_reference=None):
    """Use the same Pollen kinematics and floor fit as the navigation controller."""
    tool=os.getenv('MICRODUCK_PROJECT_DIAGNOSTICS') or shutil.which('project-diagnostics') or 'D:/CodexArtifacts/open_microduck/official-navigation-build/release/project-diagnostics.exe'
    if not Path(tool).is_file():
        raise ValueError('缺少 project-diagnostics 機身座標換算器')
    pose=packet['posture_after']
    axials=[0.]*64
    status=[0]*64
    occluded=set(pose['occluded']) | set(packet.get('masked_cells',[]))
    for p in packet['points']:
        row,col=p['row'],p['col']
        if type(row) is not int or type(col) is not int or not (0<=row<8 and 0<=col<8):
            raise ValueError('無效的 ToF 格子編號')
        i=row*8+col
        if i not in occluded and finite(p['tof_mm']) and p['tof_mm']>0:
            # RGBDFusion.point_cloud exports only status 5, positive target count.
            axials[i],status[i]=p['tof_mm'],5
    trunk_height=pose.get('trunk_height_m')
    if not finite(trunk_height) or trunk_height<=.02:trunk_height=None
    args=dict(head=pose['head'],gravity=pose['gravity'],trunk_height_m=trunk_height,axial=True,
              calibration=pose['calibration'],distance_mm=axials,status=status)
    raw=subprocess.run([tool],input=json.dumps(args)+'\n',text=True,capture_output=True,timeout=5,check=True)
    geometry=json.loads(raw.stdout)
    g=pose['gravity']
    g=[v/math.hypot(*g) for v in g]
    forward=[1-g[0]*g[0],-g[0]*g[1],-g[0]*g[2]]
    norm=math.hypot(*forward)
    if norm<.8:raise ValueError('機身俯仰過大，無法確認水平前向')
    # The board's forward guard uses a route-planning envelope. Ranging to
    # the task target uses the CAD head shell at this exposure's joint angles.
    front=pose['front_m']*forward[0]/norm
    if head_reference is not None:
        front=geometry.get('shell_front_horizontal_m')
        if not finite(front):raise ValueError('投影器未提供頭殼前緣，無法換算任務停距')
        head_reference.update(front_extent_mm=1000*front,front_reference='cad_head_shell',trunk_height_m=trunk_height,
                              trunk_height_source='contact_odometry' if trunk_height is not None else 'model_rest',
                              navigation_front_extent_mm=1000*pose['front_m'])
    zones={i['i']:i for i in geometry['zones']}
    result=[]
    for p in packet['points']:
        i=p['row']*8+p['col']
        zone=zones[i]
        cell={k:p[k] for k in ('row','col','u','v','tof_mm')}
        cell['kind']=zone['kind']
        if i not in occluded and zone['kind'] in ('floor','hit'):
            xyz=list(zone['point'])
            cell['navigation_gap_mm']=round(1000*(xyz[0]-pose['front_m']),1)
            cell['navigation_left_mm']=round(1000*xyz[1],1)
            cell['trunk_z_m']=-sum(v*w for v,w in zip(xyz,g))
            height_offset=(pose.get('calibration') or {}).get('height_offset_m',0.)
            if trunk_height is not None and finite(height_offset):
                cell['projected_floor_height_mm']=round(1000*(cell['trunk_z_m']+trunk_height+height_offset),1)
            cell['front_mm']=round(1000*(sum(v*w/norm for v,w in zip(xyz,forward))-front),1)
            cell['left_mm']=round(1000*(-g[2]*xyz[1]+g[1]*xyz[2])/norm,1)
        result.append(cell)
    return result


def repeated_measured_plane(first,latest):
    if not all(p.get('verified_sensor_pair') and p.get('observation',{}).get('found') for p in (first,latest)):
        return None,None
    if not same_stationary_view(first,latest):return None,None
    for source,other in ((first,latest),(latest,first)):
        evidence={}
        used,mm=associate(source['cells'],source['box'],source['width'],source['height'],
                          evidence=evidence,paired_plane=True)
        if mm is None:continue
        anchor=dict(source,used=[[p['row'],p['col']] for p in used],distance_mm=mm,
                    face_lateral_cm=face_lateral_cm(used),association=dict(evidence,method='repeated_measured_plane'))
        repeat=witness_surface(other,anchor)
        if repeat:
            repeat['association'].update(method='repeated_measured_plane',plane_reference=source['camera_sequence'])
            return (anchor,repeat) if source is first else (repeat,anchor)
    return None,None


def associate(cells,box,width,height,*,evidence=None,outline=None,paired_plane=False):
    used,mm=_associate(cells,box,width,height,evidence=evidence,outline=outline,paired_plane=paired_plane)
    # The two-exposure verifier needs the complete plane to check the same
    # physical zones again. Clipping its seed removes the edge witness.
    if paired_plane:return used,mm
    above=[p for p in used if not p.get('on_local_ground')]
    if len(above)>=3 and len(above)<len(used) and any(p.get('local_ground_height_mm',0)>0 for p in above):
        if evidence is not None:
            evidence['excluded_floor_zones']=[[p['row'],p['col']] for p in used if p.get('on_local_ground')]
        return above,round(statistics.median(p['front_mm'] for p in above),1)
    return used,mm


def _associate(cells,box,width,height,*,evidence=None,outline=None,paired_plane=False):
    if not isinstance(box,(list,tuple)) or len(box)!=4 or not all(finite(v) and 0<=v<=1 for v in box):
        raise ValueError('影像辨識框座標不正確')
    l,t,r,b=box
    if l>=r or t>=b:raise ValueError('影像辨識框沒有面積')
    mx,my=.08*(r-l),.08*(b-t)
    def interior(p,*,include_vertical_edge=False):
        x,y=p['u']/(width-1),p['v']/(height-1)
        return l+mx<=x<=r-mx and (t<=y<=b if include_vertical_edge else t+my<=y<=b-my)
    # The navigation floor classifier also masks low objects. Only admit
    # its floor-labelled returns when the same column intersects a hit in
    # the visual box and two adjacent rows support a near-constant depth.
    inside={(p['row'],p['col']):p for p in cells if p.get('front_mm',0)>0
            and l<=p['u']/(width-1)<=r and t<=p['v']/(height-1)<=b}
    if evidence is not None:
        evidence.update(in_box=len(inside),in_box_hits=sum(p['kind']=='hit' for p in inside.values()),
                        method='in_column')
        if inside and not evidence['in_box_hits'] and all('on_local_ground' in p for p in inside.values()):
            evidence.update(within_local_floor_band=sum(bool(p['on_local_ground']) for p in inside.values()),
                            above_local_floor_band=sum(not p['on_local_ground'] and p['local_ground_height_mm']>0
                                                       for p in inside.values()))
    if paired_plane:
        return measured_plane(inside,interior,cells,box,width,height,outline,evidence,paired=True)
    candidates={}
    for key,p in inside.items():
        if not interior(p):continue
        if p['kind']=='hit':
            candidates[key]=p
            continue
        row,col=key
        for direction in (-1,1):
            last=p
            for offset in (1,2):
                neighbor=inside.get((row+offset*direction,col))
                if not neighbor or max(abs(neighbor['tof_mm']-q['tof_mm']) for q in (p,last))>30:break
                if neighbor['kind']=='hit':
                    candidates[key]=p
                    break
                last=neighbor
            if key in candidates:break
    if len(candidates)<3:
        if evidence is not None:evidence['method']='connected_face'
        top,bottom=t*(height-1),b*(height-1)
        used,mm=connected_face(inside,interior,cells,top,bottom,evidence)
        if mm is not None:return used,mm
        return measured_plane(inside,interior,cells,box,width,height,outline,evidence)
    return dominant_surface(candidates)


def floor_at_box_edge(last,ground,bottom):
    # The last face centre and the next, nearer floor centre bracket the
    # silhouette. Their midpoint does not determine the image boundary.
    # Allow a rounded floor centre to land just inside the visual box.
    pitch=ground['v']-last['v']
    return pitch>0 and last['v']<=bottom<=ground['v']+min(2.,.08*pitch)


def measured_plane(inside,interior,cells,box,width,height,outline,evidence,*,paired=False):
    """Check the entire central patch against gravity and the two measured depth steps."""
    import numpy as np
    from PIL import Image, ImageDraw
    core=[p for p in inside.values() if interior(p)]
    rows=sorted({p['row'] for p in core})
    cols=sorted({p['col'] for p in core})
    if (len(rows)<2 or len(cols)<3 or len(core)!=len(rows)*len(cols)
            or rows[-1]-rows[0]+1!=len(rows) or cols[-1]-cols[0]+1!=len(cols)):
        return [],None
    if any(not all(finite(p.get(k)) for k in ('left_mm','trunk_z_m','front_mm','tof_mm')) for p in core):
        return [],None
    grid={(p['row'],p['col']):p for p in cells}
    top,bottom=box[1]*(height-1),box[3]*(height-1)
    backs=[]
    direct_background=[]
    for col in cols:
        first,last=inside[rows[0],col],inside[rows[-1],col]
        rim=grid.get((rows[0]-1,col));ground=grid.get((rows[-1]+1,col))
        if not rim or not ground or ground['kind']!='floor':return [],None
        if not floor_at_box_edge(last,ground,bottom) or last['tof_mm']-ground['tof_mm']<45:return [],None
        # A ray immediately above the visual top may see past the object.
        # In that case its measured depth step supplies the background directly.
        if (rim['kind'] in ('hit','floor') and rim['v']<=top<first['v']
                and rim['tof_mm']-first['tof_mm']>=60 and rim['front_mm']-first['front_mm']>=60):
            direct_background.append(col)
            continue
        if rim['kind']!='hit' or not 0<=top-rim['v']<=.5*(first['v']-rim['v']):return [],None
        if any(abs(inside[row,col]['tof_mm']-rim['tof_mm'])>30 for row in rows):
            return [],None
        back=grid.get((rows[0]-2,col))
        if back is not None:
            if back['kind'] not in ('floor','hit') or back['tof_mm']-rim['tof_mm']<60:return [],None
            backs.append(col)
    if not direct_background:
        if not backs:return [],None
        if not paired and (cols[0] not in backs or cols[-1] not in backs
                           or any(b-a>2 for a,b in zip(backs,backs[1:]))):return [],None
    # Reject floor-like and indistinct or mixed surfaces. The fit uses every
    # measured cell; missing points are never filled with model predictions.
    residual=upright_plane_residual(core,oblique=paired)
    if residual is None:return [],None
    if direct_background or paired:
        # Include the detection edges when checking for a separate nearer object.
        front=statistics.median(p['front_mm'] for p in core)
        axial=statistics.median(p['tof_mm'] for p in core)
        nearer={key:p for key,p in inside.items() if p['front_mm']<front-45 and p['tof_mm']<axial-45}
        if any(len(group)>=2 for group in surface_groups(nearer,check_axial=True)):return [],None
    overlap=None
    polygon=outline.get('polygon') if outline and outline.get('available') else None
    if polygon and len(polygon)>=3:
        mask=Image.new('1',(width,height))
        ImageDraw.Draw(mask).polygon([tuple(point) for point in polygon],fill=1)
        l,t,r,b=[round(v*(width-1 if i%2==0 else height-1)) for i,v in enumerate(box)]
        pixels=np.asarray(mask)
        common=int(pixels[t:b+1,l:r+1].sum())
        overlap=common/max(1,int(pixels.sum())+(r-l+1)*(b-t+1)-common)
        if overlap>=.7 and not all(mask.getpixel((p['u'],p['v'])) for p in core):return [],None
    if evidence is not None:
        evidence.update(method='measured_plane',silhouette_columns=cols,background_columns=sorted(backs+direct_background),
                        plane_max_residual_mm=round(residual,1),outline_iou=round(overlap,3) if overlap is not None else None,
                        outline_used=overlap is not None and overlap>=.7)
        if direct_background:evidence['direct_background_columns']=direct_background
    return sorted(core,key=lambda p:(p['row'],p['col'])),round(statistics.median(p['front_mm'] for p in core),1)


def connected_face(inside,interior,cells,top,bottom,evidence):
    # A low vertical face can be labelled floor except for a hit at its edge.
    # Each column must see the same depth in two adjacent rows inside the box.
    paired=set()
    for (row,col),p in inside.items():
        other=inside.get((row+1,col))
        if other and abs(other['tof_mm']-p['tof_mm'])<=30 and abs(other['front_mm']-p['front_mm'])<=45:
            paired.update(((row,col),(row+1,col)))
    all_cells={(p['row'],p['col']):p for p in cells if p.get('front_mm',0)>0}
    pool={k:inside[k] for k in paired}
    groups=surface_groups(pool,check_axial=True)
    competing={k for k,p in inside.items() if interior(p) and (k in paired or p['kind']=='hit')}
    eligible=[]
    for group in groups:
        core=[p for p in group if interior(p)]
        # Two face rows can both be in the detection, with one inside its
        # edge margin. Keep the central row and require the external depth
        # transitions below before accepting any such floor-labelled group.
        if core and len({p['row'] for p in core})==1 and all(p['kind']=='floor' for p in group):
            core=[p for p in group if interior(p,include_vertical_edge=True)]
            competing.update(k for k in paired if interior(inside[k],include_vertical_edge=True))
        if len(core)<4:continue
        if len({p['row'] for p in core})<2 or len({p['col'] for p in core})<2:continue
        axial=statistics.median(p['tof_mm'] for p in core)
        front=statistics.median(p['front_mm'] for p in core)
        # Limit the spread of the points being measured, including the distance
        # from the supporting obstacle return to the face, to avoid depth chains.
        hits=[p for p in group if p['kind']=='hit' and abs(p['tof_mm']-axial)<=30 and abs(p['front_mm']-front)<=45]
        edge_columns=[]
        missing_background=[]
        bracketed=[]
        if not hits:
            # On a low object the grid centres labelled "hit" can sit a few
            # pixels above the visual box. Verify both silhouette edges in each
            # column: deeper background above, consistent face, nearer floor below.
            for col in sorted({p['col'] for p in core}):
                column=sorted((p for p in core if p['col']==col),key=lambda p:p['row'])
                first,last=column[0],column[-1]
                if len(column)<2 or last['row']-first['row']+1!=len(column):continue
                rim=all_cells.get((first['row']-1,col))
                back=all_cells.get((first['row']-2,col))
                ground=all_cells.get((last['row']+1,col))
                if not rim or not ground or rim['kind']!='hit' or ground['kind']!='floor':continue
                # A zone can straddle the silhouette up to the midpoint
                # between projected centres, at either edge of the box.
                if not (0<=top-rim['v']<=.5*(first['v']-rim['v']) and
                        floor_at_box_edge(last,ground,bottom)):continue
                if max(abs(p['tof_mm']-rim['tof_mm']) for p in column)>30 or last['tof_mm']-ground['tof_mm']<45:continue
                if back and back['tof_mm']-rim['tof_mm']>=60:
                    edge_columns.append(col)
                elif not any(p['row']==first['row']-2 and p['col']==col for p in cells):
                    missing_background.append(col)
            # A single missing background zone can lie between two measured
            # depth steps. The rim, face and nearer floor must exist in all
            # three columns on the same rows. Never bridge a measured return.
            bounds={col:(min(p['row'] for p in core if p['col']==col),
                         max(p['row'] for p in core if p['col']==col)) for col in edge_columns+missing_background}
            bracketed=[c for c in missing_background if c-1 in edge_columns and c+1 in edge_columns
                       and bounds[c-1]==bounds[c]==bounds[c+1]]
            edge_columns=sorted(edge_columns+bracketed)
            if not any(c+1 in edge_columns for c in edge_columns):continue
            core=[p for p in core if p['col'] in edge_columns]
        if not compact_depth(core):
            # An oblique edge return can stretch the whole group. Keep a
            # directly witnessed, contiguous majority of the same face. Two
            # competing estimates must never resolve to an arbitrary distance.
            patches=[]
            for col in edge_columns:
                if col+1 not in edge_columns or col in bracketed or col+1 in bracketed:continue
                if bounds[col]!=bounds[col+1]:continue
                patch=[p for p in core if p['col'] in (col,col+1)]
                if 2*len(patch)>len(competing) and compact_depth(patch):patches.append(patch)
            if not patches:continue
            ranges=[statistics.median(p['front_mm'] for p in patch) for patch in patches]
            if max(ranges)-min(ranges)>30:continue
            core=max(patches,key=lambda patch:(len(patch),-statistics.pstdev(p['front_mm'] for p in patch)))
            edge_columns=sorted({p['col'] for p in core})
            bracketed=[]
        eligible.append((core,edge_columns,bracketed))
    if len(eligible)!=1:return [],None
    core,edge_columns,bracketed=eligible[0]
    if len(core)*2<=len(competing):return [],None
    if evidence is not None and edge_columns:evidence['silhouette_columns']=edge_columns
    if evidence is not None and bracketed:evidence['bracketed_background_columns']=bracketed
    return sorted(core,key=lambda p:(p['row'],p['col'])),round(statistics.median(p['front_mm'] for p in core),1)

def compact_depth(points):
    axial=[p['tof_mm'] for p in points]
    front=[p['front_mm'] for p in points]
    middle=statistics.median(front)
    return max(axial)-min(axial)<=45 and max(abs(v-middle) for v in front)<=30


def surface_groups(candidates,check_axial=False):
    remaining=set(candidates)
    groups=[]
    while remaining:
        stack=[remaining.pop()]
        group=[]
        while stack:
            key=stack.pop()
            point=candidates[key]
            group.append(point)
            row,col=key
            for neighbor in ((row-1,col),(row+1,col),(row,col-1),(row,col+1)):
                if (neighbor in remaining and abs(point['front_mm']-candidates[neighbor]['front_mm'])<=45 and
                        (not check_axial or abs(point['tof_mm']-candidates[neighbor]['tof_mm'])<=30)):
                    remaining.remove(neighbor)
                    stack.append(neighbor)
        groups.append(group)
    return groups


def dominant_surface(candidates):
    groups=surface_groups(candidates)
    group=max(groups,key=len,default=[])
    if len(group)<3 or 2*len(group)<=len(candidates):
        return [],None
    middle=statistics.median(p['front_mm'] for p in group)
    accepted=sorted((p for p in group if abs(p['front_mm']-middle)<=45),key=lambda p:(p['row'],p['col']))
    if len(accepted)<3 or 2*len(accepted)<=len(candidates):return [],None
    return accepted,round(statistics.median(p['front_mm'] for p in accepted),1)
