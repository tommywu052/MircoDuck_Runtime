"""Map obstacles constrain motion; unobserved cells never count as walls."""
import math

class KnownObstacles:
    def __init__(self,grid,radius=.18):
        self.grid=grid;self.radius=radius

    def clearance(self,p):
        g=self.grid;x,y=g.cell(p);n=math.ceil(self.radius/g.res)+2
        distance=math.inf
        for j in range(max(0,y-n),min(g.h,y+n+1)):
            for i in range(max(0,x-n),min(g.w,x+n+1)):
                if g.cells[j*g.w+i]!='#':continue
                lo=[g.origin[0]+i*g.res,g.origin[1]+j*g.res]
                distance=min(distance,math.hypot(max(lo[0]-p[0],0,p[0]-lo[0]-g.res),
                                                 max(lo[1]-p[1],0,p[1]-lo[1]-g.res)))
        return distance-self.radius

    def blocked(self,points):
        return any(self.clearance(p)<=0 for p in points)
