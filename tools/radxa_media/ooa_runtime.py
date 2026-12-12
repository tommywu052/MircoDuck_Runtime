"""Bindings to the current Duck runtime, without creating a second controller.

Not installed by ooa_dev: Isaac validation comes first. All IO must be supplied
by the hosting UI's existing runtime/gateway; this module opens no connection.
"""
import asyncio
from pathlib import Path
import time


class ExistingDuckBackend:
    def __init__(self, runtime, *, native_rpc=None, target_range=None, tof_view=None,
                 current=lambda:True, enabled=False, image_directory=None):
        self.runtime=runtime;self.native_rpc=native_rpc;self.target_range=target_range
        self.current=current;self.enabled=enabled;self.last_image=None;self.frame_id=0
        self.tof_view=tof_view
        self.images=Path(image_directory) if image_directory else None

    def status(self):
        return dict(ready=self.enabled,engine='existing RadxaRuntime / original UI gateway',
                    hardware_enabled=self.enabled,calibrated_target_range=self.target_range is not None)

    def supports(self,name):
        if not self.enabled:return False
        if name.startswith('native.') or name=='motion.velocity_pulse':return self.native_rpc is not None
        if name=='depth.target_range':return self.target_range is not None
        if name=='depth.read':return self.tof_view is not None
        if name=='vision.observe':return self.images is not None
        return True

    async def execute(self,binding,args):
        if not self.enabled or not self.current():return dict(ok=False,state='disabled')
        kind=binding['kind']
        if kind=='action':
            return await self.runtime.execute_action(args,current=self.current)
        if kind=='tool':
            tool=binding['tool']
            if tool=='duck_obstacle':return await self.runtime.set_obstacle_mode(args['mode'])
            if tool=='duck_autod':return await self.runtime.set_autod_mode(args['mode'])
            if tool=='duck_sleep':
                self.runtime.command('sleep');return dict(ok=True,state='standby')
            if tool=='duck_camera':
                from camera_inspection import inspect_scene
                jpeg,note=await inspect_scene(self.runtime,args.get('view','current'),self.current)
                if not self.current():return dict(ok=False,state='cancelled')
                self.frame_id+=1;self.images.mkdir(parents=True,exist_ok=True)
                self.last_image=self.images/('ooa-frame-'+str(self.frame_id)+'.jpg')
                self.last_image.write_bytes(jpeg)
                return dict(ok=True,state='captured',frame_id=self.frame_id,note=note,captured_at=time.time())
        if kind=='depth':
            result=self.tof_view.status()
            return dict(ok=bool(result.get('fresh')),**result)
        if kind=='target_range':
            if self.target_range is None:return dict(ok=False,error='RGB/ToF target calibration unavailable')
            return await self.target_range(args,self.frame_id)
        if kind in ('native','native_pose','velocity_pulse'):
            if self.native_rpc is None:return dict(ok=False,error='Existing UI gateway unavailable')
            if kind=='native_pose':
                try:
                    result=await self.native_rpc('robot.pose',args);await asyncio.sleep(.45)
                    return result
                finally:await self.native_rpc('robot.pose',dict(z=0.,roll=0.,pitch=0.,active=False))
            if kind=='native' and binding['method']!='robot.move':
                return await self.native_rpc(binding['method'],args)
            # Never leave a joystick command active while the model thinks.
            p={k:args[k] for k in ('vx','vy','vyaw')}
            try:
                result=await self.native_rpc('robot.move',p)
                if not result.get('ok'):return result
                deadline=time.monotonic()+args.get('duration_s',.45)
                while self.current() and time.monotonic()<deadline:
                    await asyncio.sleep(min(.1,max(0,deadline-time.monotonic())))
                    if self.current():await self.native_rpc('robot.move',p)
                return dict(ok=False,state='receipt_unverified',
                    error='Original gateway receipt requires fresh movement/heading telemetry before agent completion')
            finally:await self.native_rpc('robot.stop',{})
        return dict(ok=False,state='backend_unavailable')

    async def stop(self):
        if self.enabled:
            await self.runtime.execute_action({'action':'stop'},current=lambda:True)
