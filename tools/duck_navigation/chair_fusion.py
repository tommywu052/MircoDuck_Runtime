"""Known-colour RGB fixture + sparse ToF fusion; not a trained chair detector.

No scene labels, simulator depth pixels or simulator poses enter the controller.
The renderer supplies ideal co-located ToF; real calibration/noise is not proven.
"""
import math
import numpy as np
from PIL import Image, ImageDraw
from core import Decision


def fuse_chair(image, cells, bounds, focal_pixels, speed):
    rgb=np.asarray(image.convert('RGB')).astype(float)
    mask=(rgb[:,:,1]>60)&(rgb[:,:,1]>rgb[:,:,0]*1.35)&(rgb[:,:,1]>rgb[:,:,2]*1.25)
    h,w=mask.shape
    ys,xs=np.where(mask)
    box=None if len(xs)<120 else [float(xs.min()/w),float(ys.min()/h),float((xs.max()+1)/w),float((ys.max()+1)/h)]
    matched=[];points=[]
    x0,y0,x1,y1=bounds
    for r in range(8):
        for c in range(8):
            index=r*8+c;d=cells[index]
            if d is None or not math.isfinite(d) or not .02<d<20:continue
            left=int((x0+(x1-x0)*c/8)*w);right=int((x0+(x1-x0)*(c+1)/8)*w)
            top=int((y0+(y1-y0)*r/8)*h);bottom=int((y0+(y1-y0)*(r+1)/8)*h)
            u=((left+right)/2-w/2)/focal_pixels;v=((top+bottom)/2-h/2)/focal_pixels
            forward=float(d/math.sqrt(1+u*u+v*v))
            point={'zone':index,'x':forward,'y':-forward*u,'z':.28-forward*v,'distance_m':float(d),
                   'half_width_m':forward*(right-left)/(2*focal_pixels)}
            points.append(point)
            coverage=float(mask[top:bottom,left:right].mean()) if right>left and bottom>top else 0.
            # Majority RGB coverage reduces background assignment; it cannot remove mixed-zone ambiguity.
            if box and coverage>=.55 and point['z']>.06:
                matched.append(dict(point,coverage=coverage))
    result={'method':'known-green-colour RGB fixture + ideal 8x8 ToF; not general chair detection',
            'box':box,'matched_zones':[p['zone'] for p in matched],'matched_count':len(matched),
            'points':points,'valid':False,'gap_m':None,'trigger_distance_m':None,
            'ttc_s':None,'avoid_in_s':None,'speed_mps':speed,'in_path':False}
    if box is None or len(matched)<4:return result
    # A low quantile is more conservative than averaging chair and background ranges.
    front=float(np.percentile([p['x'] for p in matched],10))
    lateral_min=-front*((box[2]*w-w/2)/focal_pixels)
    lateral_max=-front*((box[0]*w-w/2)/focal_pixels)
    zone_uncertainty=front*math.tan(math.radians(22.5))/8
    lateral_shift=max(.28,-lateral_min+.08+.12+zone_uncertainty)
    # For a 45-degree detour, forward advance equals lateral shift.
    reaction=.25;deceleration=.4;clearance=.15
    braking=speed*speed/(2*deceleration)
    trigger=lateral_shift+clearance+speed*reaction+braking
    gap=max(0.,front+.08-.11)  # ToF origin + camera offset - body front.
    in_path=lateral_min<.08+zone_uncertainty and lateral_max>-.08-zone_uncertainty
    result.update(valid=True,front_m=front,lateral_min_m=lateral_min,lateral_max_m=lateral_max,
                  zone_uncertainty_m=zone_uncertainty,lateral_shift_m=lateral_shift,
                  gap_m=gap,trigger_distance_m=trigger,in_path=in_path,
                  ttc_s=gap/speed if in_path else None,
                  avoid_in_s=max(0.,(gap-trigger)/speed) if in_path else None,
                  timing_assumption='constant commanded approach speed; stationary chair; simulated braking parameters',
                  reaction_s=reaction,deceleration_mps2=deceleration,clearance_m=clearance)
    return result


def ahead_gap(points):
    # A zone is an angular area, not a pencil ray: distant central zones can have
    # centres outside the body corridor while their footprints cover it.
    values=[p['x']+.08-.11 for p in points if .06<p['z']<.6
            and abs(p['y'])-p.get('half_width_m',0.)<.12]
    return min(values) if values else None


class ChairNavigator:
    def __init__(self,speed=.12):
        self.speed=speed;self.odom=[0.,0.,0.];self.mode='approach';self.votes=0
        self.escape_y=None;self.pass_x=None;self.events=[];self.control_time=0.

    def snapshot(self):
        return {'mode':self.mode,'command_odometry':self.odom.copy(),'control_time_s':self.control_time,
                'events':[dict(e) for e in self.events],'localization':'completed command odometry; no simulator pose'}

    def completed(self,d):
        for _ in range(round(d.duration_s*60)):
            self.odom[2]+=d.vyaw/60
            self.odom[0]+=d.vx*math.cos(self.odom[2])/60
            self.odom[1]+=d.vx*math.sin(self.odom[2])/60
        self.control_time+=d.duration_s

    def turn(self,heading):
        error=math.atan2(math.sin(heading-self.odom[2]),math.cos(heading-self.odom[2]))
        if abs(error)<.015:return None
        return Decision('turn',vyaw=math.copysign(.6,error),duration_s=min(.5,abs(error)/.6),reason='原地分段轉向，重新量測路徑')

    def forward(self,duration,points):
        gap=ahead_gap(points)
        if gap is None or gap < .12+self.speed*duration:
            return Decision('needs_assistance',reason='預計路徑太近或距離未知，停止試探')
        return Decision('forward',vx=self.speed,duration_s=duration,reason='依新 ToF 逐段移動')

    def decide(self,fusion):
        if self.mode=='approach':
            self.votes=self.votes+1 if fusion['valid'] else 0
            if not fusion['valid']:
                return Decision('needs_assistance',reason='椅子輪廓未與至少四格可信 ToF 對應，停止')
            if self.votes<2:return Decision('observe',duration_s=.5,reason='等待第二張融合影像確認')
            if fusion['avoid_in_s'] is None:
                return Decision('needs_assistance',reason='椅子不在目前前進路徑內，停止此正面接近測試')
            # Trigger before the next segment would cross the warning distance.
            if fusion['gap_m']-self.speed*.5 <= fusion['trigger_distance_m']:
                self.escape_y=self.odom[1]-fusion['lateral_shift_m']
                self.pass_x=self.odom[0]+fusion['front_m']+.08+.9
                self.events.append({'type':'avoid_started','control_time_s':self.control_time,
                                    'gap_m':fusion['gap_m'],'ttc_s':fusion['ttc_s'],
                                    'trigger_distance_m':fusion['trigger_distance_m'],
                                    'escape_y_m':self.escape_y})
                self.mode='turn_out'
                return Decision('observe',duration_s=.25,reason='開始避讓：先停止，再向右轉')
            return self.forward(.5,fusion['points'])
        if self.mode=='turn_out':
            d=self.turn(-math.pi/4)
            if d:return d
            self.mode='shift'
        if self.mode=='shift':
            remaining=self.odom[1]-self.escape_y
            if remaining>.01:
                return self.forward(min(.5,remaining/(self.speed*abs(math.sin(self.odom[2])))),fusion['points'])
            self.mode='turn_parallel'
        if self.mode=='turn_parallel':
            d=self.turn(0.)
            if d:return d
            self.mode='pass'
        if self.mode=='pass':
            remaining=self.pass_x-self.odom[0]
            if remaining>.01:return self.forward(min(.5,remaining/self.speed),fusion['points'])
            return Decision('arrived',reason='完成有界右側繞行，停止測試')
        return Decision('needs_assistance',reason='未知狀態，停止')


def overlay(image,fusion,bounds,decision,control_time,avoid_event=None):
    canvas=image.convert('RGBA');draw=ImageDraw.Draw(canvas,'RGBA');w,h=canvas.size
    x0,y0,x1,y1=bounds;matched=set(fusion['matched_zones'])
    for r in range(8):
        for c in range(8):
            zone=r*8+c
            coords=((x0+(x1-x0)*c/8)*w,(y0+(y1-y0)*r/8)*h,
                    (x0+(x1-x0)*(c+1)/8)*w,(y0+(y1-y0)*(r+1)/8)*h)
            draw.rectangle(coords,outline=(70,180,255,180),fill=(255,150,20,80) if zone in matched else None)
            point=next((p for p in fusion['points'] if p['zone']==zone),None)
            if point:draw.text((coords[0]+2,coords[1]+2),f"{point['distance_m']:.2f}",fill='white',stroke_width=1,stroke_fill='black')
    if fusion['box']:
        b=fusion['box'];draw.rectangle((b[0]*w,b[1]*h,b[2]*w,b[3]*h),outline='lime',width=3)
    def number(value):return '--' if value is None else f'{value:.2f}'
    draw.rectangle((0,0,w,62),fill=(0,0,0,235))
    draw.text((8,6),f"t={control_time:.1f}s  v={fusion['speed_mps']:.2f}m/s  {decision.action}",fill='white')
    if avoid_event:
        timing=f"AVOIDING since {avoid_event['control_time_s']:.2f}s | start gap={avoid_event['gap_m']:.2f}m TTC={avoid_event['ttc_s']:.2f}s"
    else:
        timing=f"gap={number(fusion['gap_m'])}m  start avoidance in {number(fusion['avoid_in_s'])}s  TTC={number(fusion['ttc_s'])}s"
    draw.text((8,24),timing,fill='#ffe17b')
    draw.text((8,43),f"trigger={number(fusion['trigger_distance_m'])}m  matched={fusion['matched_count']}/64  RGB colour fixture + ideal ToF",fill='white')
    return canvas.convert('RGB')


def intersects(pose,obstacle):
    """2D oriented body rectangle vs conservative full chair footprint (evaluation only)."""
    x,y,yaw=pose;ox,oy,sx,sy=obstacle
    axes=[(1.,0.),(0.,1.),(math.cos(yaw),math.sin(yaw)),(-math.sin(yaw),math.cos(yaw))]
    forward=(math.cos(yaw),math.sin(yaw));side=(-math.sin(yaw),math.cos(yaw))
    for ax,ay in axes:
        body=.11*abs(ax*forward[0]+ay*forward[1])+.08*abs(ax*side[0]+ay*side[1])
        fixed=sx/2*abs(ax)+sy/2*abs(ay)
        if abs((ox-x)*ax+(oy-y)*ay)>=body+fixed:return False
    return True
