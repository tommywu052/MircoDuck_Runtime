"""Ideal calibrated range projection. No scene positions or object identities."""
import math


def target_ranges(cells,bounds,box,body_rotation,camera_rotation):
    """Horizontal clearance from the +11cm body-front point to ROI samples.

    Camera mount is +8cm forward/+15cm up in this explicit simulation fixture.
    Real adapters require independently measured extrinsics.
    """
    def rotate(matrix,point):return [sum(a*b for a,b in zip(row,point)) for row in matrix]
    offset=rotate(body_rotation,[-.03,0.,.15])
    l,t,r,b=box;x0,y0,x1,y1=bounds;values=[]
    for row in (2,3,4,5):
        for col in range(8):
            x=x0+(col+.5)/8*(x1-x0);y=y0+(row+.5)/8*(y1-y0)
            radial=cells[row*8+col]
            if not (l<=x<=r and t<=y<=b) or radial is None or not math.isfinite(radial) or radial<=0:continue
            ray=[1.,(1-2*x)*math.tan(math.pi/8),(1-2*y)*.75*math.tan(math.pi/8)]
            scale=radial/math.sqrt(sum(v*v for v in ray))
            point=rotate(camera_rotation,[v*scale for v in ray])
            values.append(math.hypot(offset[0]+point[0],offset[1]+point[1]))
    return values
