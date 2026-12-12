"""PC-only nominal ToF ground-plane preview. Never changes motion commands."""
import itertools
import numpy as np
from tof_geometry import point_cloud
from ground_filter import GroundExclusion


def calibrate_zones(frames,sensor,selected,head):
    """Learn ranges only for explicitly user-labelled floor zones, on the PC."""
    if (not isinstance(selected,list) or len(selected)<3 or len(selected)>32
        or any(type(i) is not int or not 32<=i<64 for i in selected)):
        raise ValueError('請選取至少 3 格確定是地面的下半部格子')
    zones={};rejected=[];sample_counts={};reject_reasons={}
    for i in sorted(set(selected)):
        samples=[f['distance_mm'][i] for f in frames if f['status'][i]==5
                 and f.get('nb_target_detected',[0]*64)[i]>0 and 80<=f['distance_mm'][i]<=3000]
        if len(samples)<max(3,int(np.ceil(len(frames)*.6))):
            rejected.append(i);reject_reasons[str(i)]='可靠樣本不足六成，不能正式校正';continue
        remaining=np.array(samples,dtype=float);modes=[];support=0;minimum=max(3,int(np.ceil(len(frames)*.2)))
        while len(remaining)>=minimum and len(modes)<3:
            centre=max(remaining,key=lambda v:int(np.sum(np.abs(remaining-v)<=8)))
            group=remaining[np.abs(remaining-centre)<=8]
            if len(group)<minimum:break
            median=float(np.median(group))
            if modes and min(abs(median-v) for v in modes)<30:break
            modes.append(median);support+=int(np.sum(np.abs(remaining-median)<=12));remaining=remaining[np.abs(remaining-median)>12]
        if not modes or support<len(frames)*.6:
            rejected.append(i);reject_reasons[str(i)]='重複穩定距離未達六成，偶發值不納入';continue
        zones[str(i)]=sorted(modes) if len(modes)>1 else modes[0]
        sample_counts[str(i)]=len(samples)
    if len(zones)<3:
        raise ValueError('穩定且可靠的指定地面格少於 3 格；請保持頭部與地面不動後重試')
    model=GroundExclusion.validated({'kind':'zones','sensor':sensor,'head_reference':head,
                                    'tolerance_mm':12,'zones':zones})
    return {'model':model,'selected_cells':sorted(set(selected)),
            'accepted_cells':[int(i) for i in zones],'rejected_cells':rejected,
            'sample_counts':sample_counts,'reject_reasons':reject_reasons,'frame_count':len(frames),
            'message':'已記錄使用者指定地面距離；尚未啟用排除'}


def estimate_ground(status, min_support=10, lower_row=5):
    cloud = point_cloud(status)
    points = cloud['points']
    candidates = [p for p in points if p['row'] >= lower_row and p['z'] >= .08]
    result = {'available': False, 'applied_to_motion': False,
              'message': '下方可靠點不足，無法估計地面', 'ground_cells': [],
              'source': 'PC nominal ToF plane fit; optical/pose calibration pending'}
    result['candidate_cells']=len(candidates)
    if len(candidates) < min_support:
        return result
    xyz = np.array([[p[k]*1000 for k in ('x','y','z')] for p in candidates])
    # At most 24 candidate rays; bounded deterministic hypotheses, entirely on PC.
    triples = list(itertools.combinations(range(len(xyz)), 3))
    triples = triples[::max(1, len(triples)//160)][:180]
    best = None
    for triple in triples:
        a,b,c = xyz[list(triple)]
        normal = np.cross(b-a,c-a)
        length = np.linalg.norm(normal)
        if length < 1e-6:
            continue
        normal /= length
        if normal[1] < 0:
            normal = -normal
        offset = float(-normal@a)
        # Reject walls and planes through the sensor. Y points nominally down.
        if normal[1] < .75 or not -500 < offset < -50:
            continue
        residual = np.abs(xyz@normal+offset)
        inside = residual <= 12
        score = (int(inside.sum()), -float(residual[inside].mean()))
        if best is None or score > best[0]:
            best = (score,inside)
    if best is None or best[0][0] < min_support:
        result['message'] = '沒有足夠一致的向下平面；不自動忽略任何格子'
        return result
    inliers = xyz[best[1]]
    centre = inliers.mean(axis=0)
    _,_,vh = np.linalg.svd(inliers-centre,full_matrices=False)
    normal = vh[-1]
    if normal[1] < 0:
        normal = -normal
    offset = float(-normal@centre)
    residual = np.abs(xyz@normal+offset)
    support = [p for p,e in zip(candidates,residual) if e<=12]
    if (normal[1] < .75 or not -500 < offset < -50 or len(support)<min_support
        or len({p['row'] for p in support})<2 or len({p['col'] for p in support})<4):
        result['message'] = '平面覆蓋不足，仍需確認地面與感測器角度'
        return result
    all_xyz = np.array([[p[k]*1000 for k in ('x','y','z')] for p in points])
    ground = [p['row']*8+p['col'] for p,e in zip(points,np.abs(all_xyz@normal+offset))
              if e<=12 and p['y']>.04]
    rmse = float(np.sqrt(np.mean(residual[residual<=12]**2)))
    result.update(available=True, normal=normal.tolist(), offset_mm=offset,
                  tolerance_mm=12, ground_cells=ground, support_cells=len(support),
                  rmse_mm=round(rmse,2), seq=cloud['seq'],
                  message='地面候選預覽；尚未套用至動作，不代表已確認可通行')
    return result


def estimate_temporal_ground(snapshots):
    """Filter intermittent returns, then fit one shared 3D plane, not per-zone baselines."""
    snapshots=[s for s in snapshots if s.get('fresh') and s.get('frame')]
    unique={s['frame']['seq']:s for s in snapshots}
    snapshots=list(unique.values())
    if len(snapshots)<3:
        return {'available':False,'message':'收集中：至少需要 3 幀不同的深度資料','ground_cells':[]}
    last=snapshots[-1]
    if any(s.get('sensor')!=last.get('sensor') or s.get('mask')!=last.get('mask') for s in snapshots):
        return {'available':False,'message':'感測器或遮罩已改變，等待新資料','ground_cells':[]}
    distances=[0.]*64;codes=[255]*64;counts=[0]*64
    sample_min=max(3,int(np.ceil(len(snapshots)*.3)))
    for i in range(64):
        samples=np.array([s['frame']['distance_mm'][i] for s in snapshots
            if s['frame']['status'][i]==5 and s['frame'].get('nb_target_detected',[0]*64)[i]>0
            and 0<s['frame']['distance_mm'][i]<=4000],dtype=float)
        if len(samples)<sample_min:continue
        centre=max(samples,key=lambda v:int(np.sum(np.abs(samples-v)<=15)))
        group=samples[np.abs(samples-centre)<=15]
        if len(group)<sample_min or len(group)<len(samples)*.6:continue
        distances[i]=float(np.median(group));codes[i]=5;counts[i]=1
    status={**last,'frame':{**last['frame'],'distance_mm':distances,'status':codes,'nb_target_detected':counts}}
    result=estimate_ground(status,min_support=8,lower_row=4)
    result.update(frame_count=len(snapshots),stable_cells=sum(c==5 for c in codes),
                  source='PC temporal robust 3D plane; height measured perpendicular to floor')
    if result['available']:
        result['tolerance_mm']=20
        result['message']='已估計地面平面；依垂直平面的離地高度判讀'
    return result
