"""Leased, sparse RGB/ToF fusion on the PC. All timing is PC arrival timing.

CAD supplies a nominal baseline, not measured optical calibration. No dense
depth, semantic object class, or hardware synchronization is fabricated.
"""
import asyncio
import base64
import json
import math
import time
from pathlib import Path
import cv2
import numpy as np
from tof_geometry import point_cloud
from rgbd_outline import rough_outline, draw_outline


CAD_SOURCE = 'tmp/xgoduck_rl_review/src/mjlab_microduck/robot/microduck/robot_allcollisions.xml'
DEFAULT = dict(hfov_deg=70., dx_mm=-22.5, dy_mm=2., dz_mm=0.,
               yaw_deg=0., pitch_deg=0., roll_deg=0., flip_x=False, flip_y=False,
               image_rotate_cw=90, near_field_mm=80., outline_enabled=True, show_groups=False)


def checked_config(data):
    result = dict(DEFAULT)
    bounds = {'hfov_deg': (30, 140), 'dx_mm': (-200, 200), 'dy_mm': (-200, 200),
              'dz_mm': (-200, 200), 'yaw_deg': (-180, 180), 'pitch_deg': (-180, 180), 'roll_deg': (-180, 180),
              'near_field_mm': (0,200)}
    for key, (low, high) in bounds.items():
        value = data.get(key, result[key])
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError('Invalid calibration value: '+key)
        result[key] = float(value)
    for key in ('flip_x', 'flip_y','outline_enabled','show_groups'):
        if key in data and type(data[key]) is not bool:
            raise ValueError('Invalid orientation: '+key)
        result[key] = data.get(key, DEFAULT[key])
    rotation = data.get('image_rotate_cw',DEFAULT['image_rotate_cw'])
    if type(rotation) is not int or rotation not in (0,90,180,270):
        raise ValueError('Image rotation must be 0/90/180/270 degrees clockwise')
    result['image_rotate_cw'] = rotation
    if data.get('camera_matrix') is not None:
        if data.get('image_width',640) != 640 or data.get('image_height',360) != 360:
            raise ValueError('Camera intrinsics must match 640x360 capture')
        k = np.asarray(data['camera_matrix'], dtype=float)
        d = np.asarray(data.get('distortion', [0]*5), dtype=float)
        if (k.shape != (3,3) or not np.isfinite(k).all() or k[0,0] <= 0 or k[1,1] <= 0
                or not np.allclose(k[2], [0,0,1]) or d.size not in (4,5,8,12,14)
                or d.ndim != 1 or not np.isfinite(d).all()):
            raise ValueError('Invalid camera matrix/distortion; expected 640x360 calibration')
        result['camera_matrix'], result['distortion'] = k.tolist(), d.tolist()
        result['image_width'], result['image_height'] = 640,360
    return result


def projection(config, width=640, height=360):
    if 'camera_matrix' in config:
        k = np.array(config['camera_matrix'], dtype=float)
        d = np.array(config['distortion'], dtype=float)
    else:
        focal = width/(2*math.tan(math.radians(config['hfov_deg']/2)))
        k = np.array([[focal,0,(width-1)/2], [0,focal,(height-1)/2], [0,0,1.]])
        d = np.zeros(5)
    rx, ry, rz = [math.radians(config[key]) for key in ('pitch_deg','yaw_deg','roll_deg')]
    cx,sx,cy,sy,cz,sz = math.cos(rx),math.sin(rx),math.cos(ry),math.sin(ry),math.cos(rz),math.sin(rz)
    r = np.array([[cz,-sz,0],[sz,cz,0],[0,0,1.]]) @ np.array([[cy,0,sy],[0,1,0],[-sy,0,cy]]) @ np.array([[1,0,0],[0,cx,-sx],[0,sx,cx]])
    t = np.array([config[key]/1000 for key in ('dx_mm','dy_mm','dz_mm')])
    return k,d,r,t


def regions(points):
    by_zone = {(p['row'],p['col']): p for p in points}
    unseen, groups = set(by_zone), []
    while unseen:
        seed = unseen.pop()
        stack, cluster = [seed], [by_zone[seed]]
        while stack:
            row,col = stack.pop()
            for other in ((row-1,col),(row+1,col),(row,col-1),(row,col+1)):
                if other in unseen and abs(by_zone[other]['tof_mm']-by_zone[(row,col)]['tof_mm']) <= 120:
                    unseen.remove(other)
                    stack.append(other)
                    cluster.append(by_zone[other])
        if len(cluster) >= 2:
            groups.append({'id': len(groups)+1, 'count': len(cluster),
                'nearest_mm': min(p['tof_mm'] for p in cluster),
                'median_mm': float(np.median([p['tof_mm'] for p in cluster])),
                'bbox': [min(p['u'] for p in cluster), min(p['v'] for p in cluster),
                         max(p['u'] for p in cluster), max(p['v'] for p in cluster)]})
    return groups


def fuse(jpeg, cloud, config, *, render_overlay=True):
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape[:2] != (360,640):
        raise ValueError('Expected the actual 640x360 CSI capture')
    k,d,r,t = projection(config)
    # Rectify before rotating so tangential distortion axes are never silently
    # reinterpreted after a 90-degree image rotation.
    if np.any(d):
        image = cv2.undistort(image,k,d,None,k)
    d = np.zeros(5)
    rotation = config.get('image_rotate_cw',90)
    fx,fy,cx,cy = k[0,0],k[1,1],k[0,2],k[1,2]
    if rotation == 90:
        image = cv2.rotate(image,cv2.ROTATE_90_CLOCKWISE)
        k = np.array([[fy,0,359-cy],[0,fx,cx],[0,0,1.]])
    elif rotation == 180:
        image = cv2.rotate(image,cv2.ROTATE_180)
        k = np.array([[fx,0,639-cx],[0,fy,359-cy],[0,0,1.]])
    elif rotation == 270:
        image = cv2.rotate(image,cv2.ROTATE_90_COUNTERCLOCKWISE)
        k = np.array([[fy,0,cy],[0,fx,639-cx],[0,0,1.]])
    height,width = image.shape[:2]
    overlay, points = image.copy() if render_overlay else None, []
    cutoff = config.get('near_field_mm',80)
    near = [p for p in cloud.get('points',[]) if p['z']*1000 < cutoff]
    source = [p for p in cloud.get('points',[]) if p['z']*1000 >= cutoff]
    if source:
        xyz = np.array([[p['x']*(-1 if config['flip_x'] else 1),
                         p['y']*(-1 if config['flip_y'] else 1),p['z']] for p in source])
        camera = xyz @ r.T + t
        pixels, _ = cv2.projectPoints(camera, np.zeros(3), np.zeros(3), k, d)
        for original,p,uv in zip(source,camera,pixels.reshape(-1,2)):
            if p[2] <= 0 or not np.isfinite(uv).all():
                continue
            u,v = int(round(uv[0])), int(round(uv[1]))
            if not (0 <= u < width and 0 <= v < height):
                continue
            b,g,red = image[v,u].tolist()
            point = dict(x=float(p[0]), y=float(p[1]), z=float(p[2]), u=u, v=v,
                         r=red,g=g,b=b,row=original['row'],col=original['col'],
                         tof_mm=round(original['z']*1000))
            points.append(point)
            if overlay is None:
                continue
            hue = int(min(1,original['z']/2)*120)
            color = cv2.cvtColor(np.uint8([[[hue,230,255]]]),cv2.COLOR_HSV2BGR)[0,0].tolist()
            cv2.circle(overlay,(u,v),7,color,-1)
            cv2.circle(overlay,(u,v),7,(255,255,255),1)
            cv2.putText(overlay,str(point['tof_mm']),(u+8,v-4),cv2.FONT_HERSHEY_SIMPLEX,.35,(255,255,255),1,cv2.LINE_AA)
    groups = regions(points)
    outline={'available':False,'reason':'外輪廓已關閉'}
    if config.get('outline_enabled',True):
        before=time.perf_counter()
        roi=config.get('outline_roi')
        if roi:
            roi=[roi[0]*(width-1),roi[1]*(height-1),roi[2]*(width-1),roi[3]*(height-1)]
        outline=rough_outline(image,points,groups,roi)
        outline['processing_ms']=round((time.perf_counter()-before)*1000,1)
        if overlay is not None:
            draw_outline(overlay,outline)
    for group in groups if overlay is not None and config.get('show_groups',False) else []:
        u0,v0,u1,v1 = group['bbox']
        cv2.rectangle(overlay,(max(0,u0-9),max(0,v0-9)),(min(width-1,u1+9),min(height-1,v1+9)),(30,220,240),1)
        cv2.putText(overlay,'G%d %dmm'%(group['id'],group['nearest_mm']),
                    (max(0,u0-9),max(13,v0-13)),cv2.FONT_HERSHEY_SIMPLEX,.4,(30,220,240),1,cv2.LINE_AA)
    presentation = {}
    if overlay is not None:
        ok, encoded = cv2.imencode('.jpg',overlay,[cv2.IMWRITE_JPEG_QUALITY,85])
        if not ok:
            raise RuntimeError('Overlay encoding failed')
        presentation['overlay_jpeg_b64'] = base64.b64encode(encoded).decode()
    ok,rgb_encoded = cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,85])
    if not ok:
        raise RuntimeError('RGB encoding failed')
    return {'points': points, 'regions': groups, 'width': width, 'height': height,
            'outline':outline,
            'near_field': {'count':len(near),'cutoff_mm':cutoff,
                           'nearest_mm':round(min(p['z'] for p in near)*1000) if near else None},
            'image_rotation_cw': rotation,
            'rgb_jpeg_b64': base64.b64encode(rgb_encoded).decode(),
            **presentation,
            'camera_matrix': k.tolist(), 'distortion': d.tolist(),
            'frame_id': 'camera_optical_frame', 'intrinsics_supplied': 'camera_matrix' in config,
            'calibration_state': '估算對齊／未實機校正', 'cad_source': CAD_SOURCE}


class RGBDFusion:
    def __init__(self, hub, tof, path, *, render_overlay=True):
        self.hub, self.tof, self.path = hub, tof, Path(path)
        self.render_overlay = render_overlay
        self.depth_restarts = 0
        self.config = dict(DEFAULT)
        if self.path.exists():
            self.config = checked_config(json.loads(self.path.read_text(encoding='utf-8')))
        self.task, self.packet = None, None
        self.generation = 0
        self.active = False
        self.lifecycle_lock = asyncio.Lock()
        self.owner_lock = asyncio.Lock()
        self.owners = {}
        self.unowned_until = 0.
        self.last_end = None
        self.at, self.lease, self.error = 0.,0.,''
        self.outline_roi=None

    def save_config(self, data):
        config = checked_config(data)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix('.tmp')
        temporary.write_text(json.dumps(config,indent=2),encoding='utf-8')
        temporary.replace(self.path)
        self.config = config
        self.packet, self.at = None, 0.

    async def start(self):
        async with self.lifecycle_lock:
            self.renew()
            if self.active:
                return
            self.packet, self.at, self.error = None,0.,''
            self.depth_restarts = 0
            await self.tof.start()
            self.generation += 1
            self.active = True
            self.task = asyncio.create_task(self.run(self.generation))

    def renew(self):
        self.lease = time.monotonic()+5

    async def mission_lease(self, owner, release):
        """Keep the mission worker alive without transferring JPEGs on each renewal."""
        async with self.owner_lock:
            now = time.monotonic()
            self.owners = {key: until for key, until in self.owners.items() if until > now}
            if release:
                held = self.owners.pop(owner, None)
                if held is not None and not self.owners and self.unowned_until <= now:
                    await self.stop()
                    await self.tof.stop('mission_released')
            else:
                await self.start()
                self.owners[owner] = self.lease
            return dict(running=self.active, generation=self.generation, owners=len(self.owners))

    async def stop(self):
        async with self.lifecycle_lock:
            task, self.task = self.task, None
            self.active = False
            if task:
                task.cancel()
                await asyncio.gather(task,return_exceptions=True)
            self.packet, self.at, self.lease = None,0.,0.
            self.outline_roi=None

    def status(self, images=False):
        age = time.monotonic()-self.at if self.at else None
        running = self.active
        live = running and age is not None and age < 1
        value = {**(self.packet or {})} if live else {}
        if not images:
            value.pop('rgb_jpeg_b64',None)
            value.pop('overlay_jpeg_b64',None)
        value.update(running=running, generation=self.generation, last_fusion_end=self.last_end,
                     fresh=bool(live and value.get('paired')),
                     stream='viewer' if self.render_overlay else 'mission', depth_restarts=self.depth_restarts,
                     age_s=round(age,3) if age is not None else None,
                     outline_selection=self.outline_roi,
                     config=self.config, error=self.error,
                     message=self.error or (('RGB＋ToF 更新中' if value.get('paired') else 'RGB 已取像，等待 ToF 時間配對') if live else '等待影像與深度' if running else '融合顯示已停止'))
        depth = self.tof.status()
        value['depth_source'] = dict(running=depth['running'], age_s=depth['age_s'],
                                     seq=(depth['frame'] or {}).get('seq'), error=depth['error'],
                                     last_end=depth.get('last_end'))
        return value

    async def pump(self,generation):
        frames = self.hub.frames()
        try:
            async for sequence,captured,jpeg in frames:
                if not self.active or generation != self.generation:
                    break
                paired = self.tof.nearest(captured)
                # Wait briefly for a closer ToF arrival instead of always pairing
                # RGB with the preceding sample (which can be almost 200 ms old).
                deadline = time.monotonic()+.22
                while (not paired or paired['skew_s'] > .10) and time.monotonic() < deadline:
                    await asyncio.sleep(.015)
                    paired = self.tof.nearest(captured)
                cloud = point_cloud(paired) if paired else {'points': []}
                calibration=self.config
                config=dict(calibration)
                config['outline_roi']=self.outline_roi
                packet = await asyncio.to_thread(fuse,jpeg,cloud,config,render_overlay=self.render_overlay)
                if not self.active or generation != self.generation:
                    break
                # An edit during OpenCV processing must not publish the old mask.
                if calibration is not self.config or (paired and paired.get('mask') != self.tof.mask.metadata()):
                    continue
                packet['masked_cells'] = cloud.get('masked_cells', [])
                packet.update(seq=sequence, tof_seq=cloud.get('seq'), paired=bool(paired and cloud.get('fresh')),
                    skew_ms=round(paired['skew_s']*1000,1) if paired else None,
                    timing='PC arrival-time pairing, not hardware exposure synchronization')
                if packet['paired']:
                    raw=paired['frame']
                    packet['raw_tof_diagnostic']={k:raw[k] for k in ('seq','distance_mm','status','nb_target_detected')
                                                  if k in raw}
                self.packet, self.at = packet,time.monotonic()
        finally:
            await frames.aclose()

    async def run(self,generation):
        pump = asyncio.create_task(self.pump(generation))
        next_reconnect = time.monotonic()
        cause = 'lease_expired'
        try:
            while self.active and generation == self.generation and time.monotonic() < self.lease:
                self.tof.renew()
                if pump.done():
                    cause = 'camera_stream_ended'
                    await pump
                    break
                if (self.tof.task is None or self.tof.task.done()) and time.monotonic() >= next_reconnect:
                    self.depth_restarts += 1
                    self.packet, self.at = None, 0.
                    await self.tof.start()
                    next_reconnect = time.monotonic()+min(4,self.depth_restarts)
                await asyncio.sleep(.1)
        except asyncio.CancelledError:
            cause = 'stopped'
            raise
        except Exception as error:
            cause = type(error).__name__
            self.error = '融合取像失敗：'+str(error)[:180]
        finally:
            # Draining the RGB generator may take time. It no longer renews
            # depth. A new request must start a new supervisor immediately.
            if generation == self.generation:
                self.active = False
                self.last_end = dict(generation=generation,cause=cause,unix_s=time.time(),
                                     rgb_seq=(self.packet or {}).get('seq'),tof_seq=(self.packet or {}).get('tof_seq'))
            pump.cancel()
            await asyncio.gather(pump,return_exceptions=True)
