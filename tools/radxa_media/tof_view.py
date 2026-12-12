"""Leased, read-only view of an existing tofd socket over the media SSH link."""
import asyncio
import json
import logging
import math
import os
import shlex
import time
from collections import deque
from contextlib import suppress
from tof_mask import ToFMask

# Only subscribes to the daemon. Never starts it or touches an I2C device.
BOARD_READER = '''import socket,json,time,sys
s=socket.socket(socket.AF_UNIX);s.settimeout(2)
try:
 s.connect('/run/tofd/tof.sock')
 s.sendall((json.dumps({'jsonrpc':'2.0','id':1,'method':'tof.stream','params':{}})+'\\n').encode())
 buf=b''; end=time.monotonic()+60; last=0
 while time.monotonic()<end:
  try: data=s.recv(65536)
  except socket.timeout: continue
  if not data: break
  buf+=data
  if len(buf)>262144: raise ValueError('oversized ToF message')
  while b'\\n' in buf:
   line,buf=buf.split(b'\\n',1); msg=json.loads(line)
   now=time.monotonic()
   if msg.get('method')!='tof.frame' or now-last>=.18:
    print(json.dumps(msg),flush=True)
    if msg.get('method')=='tof.frame': last=now
except Exception as e:
 print(json.dumps({'view_error':type(e).__name__}),flush=True)
finally: s.close()
'''


def validated_frame(value):
    if value.get('rows') != 8 or value.get('cols') != 8:
        raise ValueError('not an 8x8 frame')
    for key in ('distance_mm', 'status'):
        items = value.get(key)
        if not isinstance(items, list) or len(items) != 64:
            raise ValueError('incomplete depth frame')
        if any(type(x) not in (int, float) or not math.isfinite(x) for x in items):
            raise ValueError('invalid depth values')
    frame = {k: value.get(k) for k in ('rows', 'cols', 'distance_mm', 'status', 'seq', 'at_us')}
    if 'nb_target_detected' in value:
        counts = value['nb_target_detected']
        if not isinstance(counts, list) or len(counts) != 64 or any(type(x) is not int or not 0 <= x <= 255 for x in counts):
            raise ValueError('invalid target counts')
        frame['nb_target_detected'] = counts
    return frame


class ToFView:
    def __init__(self, device, mask_path=None, *, lease_owner='media-tof-view', min_interval_s=.18):
        self.device = device
        self.lease_owner = lease_owner
        self.min_interval_s = min_interval_s
        self.mask = ToFMask(mask_path)
        self.task = self.channel = None
        self.lifecycle_lock = asyncio.Lock()
        self.frame = None
        self.at = self.lease = 0.
        self.sensor = None
        self.hz = None
        self.error = ''
        self.last_end = None
        self.stop_requested = None
        self.history = deque(maxlen=24)

    def renew(self):
        self.lease = time.monotonic()+5

    async def start(self):
        async with self.lifecycle_lock:
            self.renew()
            if self.task is None or self.task.done():
                self.frame, self.at, self.error = None, 0., ''
                self.stop_requested = None
                self.history.clear()
                self.task = asyncio.create_task(self.observe_subscription())

    async def stop(self, reason='explicit_stop'):
        async with self.lifecycle_lock:
            task, self.task = self.task, None
            self.stop_requested = reason
            self.lease = 0.
            if self.channel:
                self.channel.close()
            if task:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
            self.frame, self.at = None, 0.
            self.history.clear()

    async def observe_subscription(self):
        ended = None
        try:
            ended = await self.run()
        finally:
            cause = self.stop_requested or ended or self.error or (
                'lease_expired' if time.monotonic() >= self.lease else 'stream_ended')
            self.last_end = dict(cause=cause, tof_seq=(self.frame or {}).get('seq'), unix_s=time.time())
            logging.getLogger(__name__).warning('ToF subscription ended owner=%s cause=%s seq=%s',
                                                self.lease_owner,cause,self.last_end['tof_seq'])

    def nearest(self, captured, max_skew=.25):
        if not self.history:
            return None
        at, frame = min(self.history, key=lambda item: abs(item[0]-captured))
        if abs(at-captured) > max_skew or time.monotonic()-at > 1:
            return None
        return {'fresh': True, 'frame': frame, 'sensor': self.sensor, 'mask': self.mask.metadata(),
                'skew_s': abs(at-captured), 'received_at': at}

    def status(self):
        age = time.monotonic()-self.at if self.at else None
        running = bool(self.task and not self.task.done())
        fresh = running and age is not None and age < 1.5
        return {'running': running, 'fresh': fresh, 'mask': self.mask.metadata(),
                'frame': self.frame if fresh else None,
                'sensor': self.sensor, 'hz': self.hz,
                'age_s': round(age, 2) if age is not None else None,
                'error': self.error, 'last_end': self.last_end,
                'message': ('深度資料更新中' if fresh else self.error or
                            ('等待有效深度資料…' if running else '深度顯示已停止'))}

    def accept(self, message):
        if message.get('method') == 'tof.frame':
            self.frame = validated_frame(message['params'])
            self.at, self.error = time.monotonic(), ''
            self.history.append((self.at, self.frame))
            if 'nb_target_detected' in self.frame and not self.sensor:
                self.sensor = 'VL53L5CX'
        elif message.get('method') == 'tof.unavailable':
            self.error = '感測器未就緒：'+str(message.get('params', {}).get('reason', '資料中斷'))[:200]
            self.frame, self.at = None, 0.
            self.history.clear()
        elif 'result' in message:
            result = message['result']
            self.sensor, self.hz = result.get('sensor'), result.get('hz')
            if result.get('unavailable'):
                self.error = '感測器未就緒：'+str(result['unavailable'])[:200]
        elif 'view_error' in message:
            self.error = '無法讀取 ToF：驅動未啟動、感測器未就緒或權限不足（'+str(message['view_error'])+'）'
        elif 'error' in message:
            self.error = 'ToF 訂閱失敗'

    async def sensor_lease(self, active):
        """Renew/release only this viewer's owner on lease-aware daemons."""
        reader, writer = await asyncio.wait_for(
            asyncio.open_unix_connection('/run/tofd/tof.sock'), 1.)
        try:
            request = dict(jsonrpc='2.0', id=1, method='tof.set_active',
                           params=dict(active=active, owner=self.lease_owner))
            writer.write((json.dumps(request)+'\n').encode())
            await asyncio.wait_for(writer.drain(), 1.)
            answer = json.loads(await asyncio.wait_for(reader.readline(), 1.))
            if not answer.get('result', {}).get('accepted'):
                raise RuntimeError('ToF sensor lease rejected')
        finally:
            writer.close()
            with suppress(OSError): await writer.wait_closed()

    async def run_local(self):
        writer = None
        lease_supported, next_renew = False, 0.
        try:
            reader, writer = await asyncio.open_unix_connection('/run/tofd/tof.sock')
            self.channel = writer
            writer.write(b'{"jsonrpc":"2.0","id":1,"method":"tof.stream"}\n')
            await writer.drain()
            last = -1e9
            while time.monotonic() < self.lease:
                if lease_supported and time.monotonic() >= next_renew:
                    await self.sensor_lease(True)
                    next_renew = time.monotonic()+1.
                try:
                    line = await asyncio.wait_for(reader.readline(), .5)
                except asyncio.TimeoutError:
                    continue
                if not line:
                    self.error = 'ToF 資料連線已中斷'
                    break
                value = json.loads(line)
                if 'lease_owners' in value.get('result', {}):
                    lease_supported = True
                now = time.monotonic()
                if value.get('method') != 'tof.frame' or now-last >= self.min_interval_s:
                    self.accept(value)
                    if value.get('method') == 'tof.frame': last = now
            else:
                return 'lease_expired'
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self.error = 'ToF 連線中斷（'+type(exc).__name__+'）'
        finally:
            if lease_supported:
                # An unacknowledged release still expires in the daemon after 3 s.
                with suppress(Exception): await self.sensor_lease(False)
            if writer:
                writer.close()
                with suppress(OSError): await writer.wait_closed()
            self.channel = None

    async def run(self):
        if os.environ.get('RADXA_LOCAL') == '1':
            return await self.run_local()
        try:
            while time.monotonic() < self.lease:
                self.channel = await self.device.channel('python3 -u -c '+shlex.quote(BOARD_READER))
                channel = self.channel
                buffered = b''
                opened = time.monotonic()
                try:
                    while time.monotonic() < self.lease and time.monotonic()-opened < 55:
                        if channel.recv_ready():
                            buffered += channel.recv(65536)
                            if len(buffered) > 262144:
                                raise ValueError('oversized ToF message')
                            while b'\n' in buffered:
                                line, buffered = buffered.split(b'\n', 1)
                                self.accept(json.loads(line))
                        elif channel.exit_status_ready() or channel.closed:
                            self.error = self.error or 'ToF 資料連線已中斷'
                            break
                        await asyncio.sleep(.05)
                finally:
                    channel.close()
                    self.channel = None
                # No repeated connection attempts after a socket/driver failure.
                if self.error:
                    return
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self.error = 'ToF 連線中斷（'+type(exc).__name__+'）'
        finally:
            if self.channel:
                self.channel.close()
                self.channel = None
