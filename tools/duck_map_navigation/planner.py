"""Conservative disc-footprint planning on the actual mapd occupancy grid."""
import hashlib
import heapq
import math

RADIUS = .15  # 10 cm circumscribed body radius + 5 cm tracking/clearance allowance.
BODY_RADIUS = .10


def leg_arrival_tolerance(distance):
    # A short corner must require actual approach, not be "arrived" at start.
    return min(.08,max(.02,.4*distance))


class Grid:
    def __init__(self, data, radius=RADIUS, unknown_clearance_advisory=False):
        self.data = data
        self.res = float(data['res_m'])
        self.w, self.h = int(data['width']), int(data['height'])
        self.origin = data['origin']
        self.cells = data['cells']
        if not .005 <= self.res <= .2 or not 0 < self.w*self.h <= 1000000 or len(self.cells) != self.w*self.h:
            raise ValueError('地圖格式或大小不正確')
        self.radius = radius
        self.unknown_clearance_advisory = unknown_clearance_advisory
        # Bounded tolerance for coarse map boundaries, not a measured body size.
        # Only current pose/departure may use it; destinations retain full margin.
        self.body_boundary_tolerance = min(self.res/2, .0125)
        self.departure_radius = max(0., min(BODY_RADIUS, radius)-self.body_boundary_tolerance)
        # Candidate cell centres include the blocked cell's half diagonal.
        # Swept segments are additionally checked at their actual coordinates.
        reach = radius + math.sqrt(2)*self.res/2
        n = math.ceil(reach/self.res)
        offsets = [(dx,dy) for dy in range(-n,n+1) for dx in range(-n,n+1)
                   if math.hypot(dx,dy)*self.res <= reach]
        self.free = set()
        for y in range(self.h):
            for x in range(self.w):
                if self.cells[y*self.w+x] != '.': continue
                if all(0 <= x+dx < self.w and 0 <= y+dy < self.h and
                       (self.cells[(y+dy)*self.w+x+dx] == '.' or
                        unknown_clearance_advisory and self.cells[(y+dy)*self.w+x+dx] == '?') for dx,dy in offsets):
                    self.free.add((x,y))
        self.version = hashlib.sha256(repr((self.res,self.origin,self.w,self.h,self.cells,
                                           self.radius,self.unknown_clearance_advisory)).encode()).hexdigest()[:16]
        self.nearby={}

    def cell(self, p):
        return (math.floor((p[0]-self.origin[0])/self.res), math.floor((p[1]-self.origin[1])/self.res))

    def center(self, cell):
        return [self.origin[0]+(cell[0]+.5)*self.res, self.origin[1]+(cell[1]+.5)*self.res]

    def safe(self, p, margin=0., radius=None):
        cell=self.cell(p)
        x,y=cell
        if not (0<=x<self.w and 0<=y<self.h) or self.cells[y*self.w+x]!='.':return False
        if cell not in self.nearby:
            n=math.ceil((self.radius+.01)/self.res)+1;x,y=cell
            self.nearby[cell]=[(self.origin[0]+i*self.res,self.origin[1]+j*self.res)
                for j in range(y-n,y+n+1) for i in range(x-n,x+n+1)
                if not (0<=i<self.w and 0<=j<self.h) or
                (self.cells[j*self.w+i]!='.' and not
                 (self.unknown_clearance_advisory and self.cells[j*self.w+i]=='?'))]
        return all(math.hypot(max(x-p[0],0.,p[0]-x-self.res),
                             max(y-p[1],0.,p[1]-y-self.res))>(self.radius if radius is None else radius)+margin
                   for x,y in self.nearby[cell])

    def body_accepted(self, p):
        return self.safe(p, radius=self.departure_radius)

    def plan_test_departure(self, start, goal):
        """Preview a centre-only exit to the nearest fully clear planning cell.

        This is explicitly a supervised test connector, not body clearance.
        The remainder and destination retain the normal 15 cm planning radius.
        """
        try:return self.plan(start,goal)
        except ValueError:
            if self.safe(start) or not self.safe(start,radius=0.) or not self.safe(goal):raise
        for cell in sorted(self.free,key=lambda c:math.dist(self.center(c),start)):
            join=self.center(cell)
            if not self.line(start,join,radius=0.):continue
            try:rest=self.plan(join,goal)
            except ValueError:continue
            return dict(rest,points=[list(start)]+rest['points'],
                        length_m=math.dist(start,join)+rest['length_m'],test_departure=True)
        raise ValueError('目前位置無法沿已觀測空地連接預覽路線')

    def line(self, a, b, radius=None, departure=False):
        # Distance to obstacles is 1-Lipschitz. Half the sampling interval added
        # to radius guarantees the complete continuous segment, not just samples.
        distance=math.dist(a,b);count=max(1,math.ceil(distance/.005));margin=distance/count/2
        base=self.radius if radius is None else radius
        # Depart a marginal map boundary toward full clearance. Radius grows
        # with slope 1, so tolerance cannot carry a route along a narrow edge.
        ramp=departure and not self.safe(a,margin,radius=base)
        if not all(self.safe([a[i]+(b[i]-a[i])*k/count for i in (0,1)],margin*(2 if ramp else 1),
                             min(base,self.departure_radius+distance*k/count) if ramp else base)
                   for k in range(count+1)):return False
        return True

    def plan(self, start, goal):
        if not self.body_accepted(start): raise ValueError('地圖通行檢查：目前身體範圍進入障礙或未掃描區域')
        if not self.safe(goal): raise ValueError('目標位於障礙、未知區域或太靠近邊緣，請選綠色區域較內側')
        if self.line(start,goal,departure=True):
            return dict(points=[list(start),list(goal)],length_m=math.dist(start,goal),
                        map_version=self.version,clearance_radius_m=self.radius)
        def connect(p,departure=False):
            for c in sorted(self.free,key=lambda c:math.dist(self.center(c),p)):
                if self.line(p,self.center(c),departure=departure):return c
            raise ValueError('無法把實際座標安全連接到通行區域')
        first,last=connect(start,True),connect(goal)
        cost={first:0.}; previous={}; queue=[(0.,first)];edges={}
        while queue:
            _,node=heapq.heappop(queue)
            if node==last: break
            x,y=node
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                other=(x+dx,y+dy)
                if other not in self.free: continue
                if dx and dy and ((x+dx,y) not in self.free or (x,y+dy) not in self.free): continue
                edge=tuple(sorted((node,other)))
                if edge not in edges:edges[edge]=self.line(self.center(node),self.center(other))
                if not edges[edge]:continue
                new=cost[node]+math.hypot(dx,dy)
                if new < cost.get(other,math.inf):
                    cost[other]=new;previous[other]=node
                    heapq.heappush(queue,(new+math.dist(other,last),other))
        if last not in cost: raise ValueError('目前位置與目標之間沒有足夠寬的已知通道，請補掃或另選目標')
        nodes=[last]
        while nodes[-1]!=first: nodes.append(previous[nodes[-1]])
        raw=[list(start)]+[self.center(p) for p in reversed(nodes)]+[list(goal)]
        path=[raw[0]];i=0
        while i<len(raw)-1:
            j=len(raw)-1
            while j>i+1 and not self.line(raw[i],raw[j],departure=i==0): j-=1
            if not self.line(raw[i],raw[j],departure=i==0): raise ValueError('無法連接實際起點或終點')
            if math.dist(path[-1],raw[j])>1e-9:path.append(raw[j])
            i=j
        return dict(points=path,length_m=sum(math.dist(a,b) for a,b in zip(path,path[1:])),
                    map_version=self.version,clearance_radius_m=self.radius)

    def next_leg(self, path, maximum=.30):
        # Look ahead along the checked polyline, including beyond a nearby
        # corner. Stopping within the arrival tolerance of that corner and
        # choosing it again otherwise makes the route stall indefinitely.
        # A shortcut is accepted only after a complete swept-clearance check.
        start=path[0];candidates=[];remaining=maximum
        for a,b in zip(path,path[1:]):
            distance=math.dist(a,b)
            if distance<1e-9:continue
            length=min(distance,remaining);count=max(1,math.ceil(length/.01))
            candidates.extend([[a[i]+(b[i]-a[i])*length*k/count/distance
                                for i in (0,1)] for k in range(1,count+1)])
            remaining-=length
            if remaining<=1e-9:break
        for target in reversed(candidates):
            if self.line(start,target,departure=True):return target
        raise ValueError('目前位置無法安全連接下一段路線')


def relative_goal(start, goal):
    dx,dy=goal[0]-start[0],goal[1]-start[1]
    c,s=math.cos(start[2]),math.sin(start[2])
    return [c*dx+s*dy,-s*dx+c*dy]


def segment_distance(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1];d=dx*dx+dy*dy
    t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/d)) if d else 0.
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)
