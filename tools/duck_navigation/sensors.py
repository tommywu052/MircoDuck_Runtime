"""Ideal co-located 45-degree 8x8 ToF projection; real calibration/noise not modeled."""
import math
import numpy as np


def distance(values, percentile=50):
    a=np.asarray(values,dtype=float)
    good=a[np.isfinite(a)&(a>.02)&(a<20)]
    return float(np.percentile(good,percentile)) if good.size else None


def tof_from_depth(depth, focal_pixels):
    h,w=depth.shape
    half=focal_pixels*math.tan(math.radians(22.5))
    x0,x1=max(0,int(w/2-half)),min(w,int(w/2+half))
    y0,y1=max(0,int(h/2-half)),min(h,int(h/2+half))
    xs=np.linspace(x0,x1,9).astype(int);ys=np.linspace(y0,y1,9).astype(int)
    yy,xx=np.mgrid[:h,:w]
    radial=depth*np.sqrt(1+((xx+.5-w/2)/focal_pixels)**2+((yy+.5-h/2)/focal_pixels)**2)
    cells=[distance(radial[ys[r]:ys[r+1],xs[c]:xs[c+1]]) for r in range(8) for c in range(8)]
    return cells,(x0/w,y0/h,x1/w,y1/h)


def target_distance(cells, bounds, detection):
    if not detection:return None
    b=detection['box'];x,y=(b[0]+b[2])/2,(b[1]+b[3])/2
    x0,y0,x1,y1=bounds
    if not(x0<=x<x1 and y0<=y<y1):return None
    c=min(7,int((x-x0)/(x1-x0)*8));r=min(7,int((y-y0)/(y1-y0)*8))
    return cells[r*8+c]


def corridor_distance(cells):
    return distance([cells[r*8+c] if cells[r*8+c] is not None else float('nan')
                     for r in (3,4) for c in (3,4)],10)


def door_geometry(cells, detection):
    """Fit a local vertical surface from sparse ranges, intersect bbox edge rays.

    Returns camera-frame XY only. Assumes a planar door and calibrated 82.2deg
    RGB horizontal FOV; rejects clipped boxes and nonplanar depth. No scene IDs.
    """
    if not detection:return None
    left,_,right,_=detection['box']
    if left<.02 or right>.98:return None
    points=[]
    for c in range(8):
        radial=distance([cells[r*8+c] if cells[r*8+c] is not None else float('nan') for r in (3,4)])
        if radial is None:continue
        a=math.atan((1-(c+.5)/4)*math.tan(math.radians(22.5)))
        # Centre rows are half a cell above/below the optical axis.
        horizontal=radial/math.sqrt(1+(math.tan(math.radians(22.5))/8)**2)
        points.append([horizontal*math.cos(a),horizontal*math.sin(a)])
    if len(points)<6:return None
    p=np.asarray(points)
    center=p.mean(axis=0)
    _,_,vt=np.linalg.svd(p-center)
    normal=vt[-1]
    if np.max(np.abs((p-center)@normal))>.035:return None
    if normal@center<0:normal=-normal
    d=float(normal@center)
    if d<.25:return None
    ends=[]
    for x in (left,right):
        a=math.atan((1-2*x)*math.tan(math.radians(41.1)))
        ray=np.array([math.cos(a),math.sin(a)])
        denominator=float(normal@ray)
        if denominator<.15:return None
        radial=d/denominator
        if not .25<radial<5:return None
        ends.append(ray*radial)
    target=(ends[0]+ends[1])/2
    return {'center_xy':target.tolist(),'normal_xy':normal.tolist(),
            'plane_residual_m':float(np.max(np.abs((p-center)@normal)))}
