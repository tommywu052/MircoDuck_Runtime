"""VL53L5CX ULD count-enabled worker and compatible read-only tof.stream server.

The sensor lives in a child process so a stalled vendor init can be terminated.
Only this service owns the selected I2C sensor; stop native tofd before starting.
"""
import argparse
import asyncio
import contextlib
import ctypes
import json
import os
from pathlib import Path
import signal
import select
import sys
import time


def worker(args):
    import fcntl
    lock = open('/run/tofd/counts-driver.lock', 'w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    lib = ctypes.CDLL(args.lib)
    lib.vl5_open.argtypes = [ctypes.c_char_p, ctypes.c_uint8]
    lib.vl5_start.argtypes = [ctypes.c_uint8]
    lib.vl5_get_frame_counts.argtypes = [ctypes.POINTER(ctypes.c_int16),
                                       ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_uint8)]
    def check(rc, stage):
        if rc: raise RuntimeError(f'{stage}: ULD status {rc}')
    opened = False
    try:
        check(lib.vl5_open(args.bus.encode(), 0x29), 'open')
        opened = True
        if lib.vl5_is_alive() != 1: raise RuntimeError(args.sensor+' ID handshake failed')
        print(json.dumps({'stage': 'initializing'}), flush=True)
        check(lib.vl5_init(), 'initialize')
        print(json.dumps({'stage': 'standby'}), flush=True)
        ranging = False
        distances, statuses, counts = (ctypes.c_int16*64)(), (ctypes.c_uint8*64)(), (ctypes.c_uint8*64)()
        seq, started, last_frame = 0, time.monotonic(), time.monotonic()
        while True:
            if select.select([sys.stdin], [], [], max(.02, .5/args.hz) if ranging else .5)[0]:
                line = sys.stdin.readline()
                if not line: break
                enabled = bool(json.loads(line).get('active'))
                if enabled != ranging:
                    check(lib.vl5_start(args.hz) if enabled else lib.vl5_stop(),
                          'start ranging' if enabled else 'stop ranging')
                    ranging = enabled
                    last_frame = time.monotonic()
                    print(json.dumps({'stage': 'ranging' if ranging else 'standby'}), flush=True)
            if not ranging: continue
            ready = lib.vl5_data_ready()
            if ready < 0: raise RuntimeError('sensor data-ready read failed')
            if ready:
                check(lib.vl5_get_frame_counts(distances, statuses, counts), 'read frame')
                seq += 1
                last_frame = time.monotonic()
                print(json.dumps({'rows': 8, 'cols': 8, 'seq': seq,
                    'at_us': int((last_frame-started)*1e6),
                    'distance_mm': list(distances), 'status': list(statuses),
                    'nb_target_detected': list(counts)}), flush=True)
            elif time.monotonic()-last_frame > 5:
                raise RuntimeError('sensor stopped producing frames')
    except Exception as exc:
        print(json.dumps({'worker_error': str(exc)}), flush=True)
        return 1
    finally:
        # No vendor stop on an unhealthy bus: it too may block. Parent bounds life.
        if opened: lib.vl5_close()


from tof_recovery import RecoveryMixin

class Server(RecoveryMixin):
    def __init__(self, args):
        self.args, self.clients = args, set()
        self.state, self.child, self.last = 'bringing the sensor up', None, 0.
        self.initialized = False
        self.init_recovery()
        self.active_until = 0.
        self.commanded = False

    async def activation(self):
        # A renewable lease stops ranging if the bridge disappears.
        while True:
            enabled = time.monotonic() < self.active_until
            if self.initialized and enabled != self.commanded and self.child and self.child.returncode is None:
                try:
                    self.child.stdin.write((json.dumps({'active': enabled})+'\n').encode())
                    await self.child.stdin.drain()
                    self.commanded = enabled
                    self.command_started_at = time.monotonic() if enabled else 0.
                except (BrokenPipeError, ConnectionResetError):
                    self.initialized = False
                    self.commanded = False
            await asyncio.sleep(.25)

    def result(self):
        result = {'accepted': True, 'rows': 8, 'cols': 8, 'hz': self.args.hz,
                  'driver': 'count-enabled-uld-v1', 'target_count_enabled': True}
        if self.state: result['unavailable'] = self.state
        if self.initialized: result['sensor'] = self.args.sensor
        result['ranging'] = self.commanded
        result['initialized'] = self.initialized
        result['recovery'] = self.recovery_status()
        return result

    async def subscriber(self, reader, writer):
        queue = asyncio.Queue(maxsize=1)
        try:
            request = json.loads(await asyncio.wait_for(reader.readline(), 5))
            if request.get('method') == 'tof.set_active':
                enabled = request.get('params', {}).get('active')
                if not isinstance(enabled, bool): raise ValueError('active must be boolean')
                self.active_until = time.monotonic()+3 if enabled else 0.
                writer.write((json.dumps({'jsonrpc': '2.0', 'id': request.get('id'),
                                          'result': {'accepted': True}})+'\n').encode())
                await writer.drain()
                return
            if request.get('method') == 'tof.status':
                writer.write((json.dumps({'jsonrpc':'2.0','id':request.get('id'),'result':self.result()})+'\n').encode())
                await writer.drain()
                return
            if request.get('method') != 'tof.stream': return
            writer.write((json.dumps({'jsonrpc': '2.0', 'id': request.get('id'),
                                      'result': self.result()})+'\n').encode())
            await writer.drain()
            self.clients.add(queue)
            while True:
                try: packet = await asyncio.wait_for(queue.get(), 1)
                except asyncio.TimeoutError:
                    if reader.at_eof(): break
                    continue
                writer.write(packet)
                await asyncio.wait_for(writer.drain(), 2)
        except (ConnectionError, asyncio.TimeoutError, ValueError):
            pass
        finally:
            self.clients.discard(queue)
            writer.close()
            with contextlib.suppress(ConnectionError): await writer.wait_closed()

    def broadcast(self, message):
        packet = (json.dumps(message)+'\n').encode()
        for queue in tuple(self.clients):
            if queue.full(): queue.get_nowait()
            queue.put_nowait(packet)

    async def sensor_once(self):
        try:
            self.child = await asyncio.create_subprocess_exec(sys.executable, '-u', __file__,
                '--worker', '--bus', self.args.bus, '--lib', self.args.lib, '--hz', str(self.args.hz),
                '--sensor', self.args.sensor,
                stdout=asyncio.subprocess.PIPE, stdin=asyncio.subprocess.PIPE)
            initializing, deadline = True, time.monotonic()+60
            while True:
                line = await self.read_worker_line(initializing, deadline)
                if not line: raise RuntimeError('sensor worker exited')
                value = json.loads(line)
                if 'worker_error' in value: raise RuntimeError(value['worker_error'])
                if value.get('stage') in ('standby', 'ranging'):
                    initializing, self.initialized = False, True
                    self.note_stage(value['stage'])
                    self.state = 'standby' if value['stage'] == 'standby' else ''
                    if self.state:
                        self.broadcast({'jsonrpc': '2.0', 'method': 'tof.unavailable',
                                        'params': {'reason': 'standby'}})
                if 'distance_mm' not in value: continue
                self.note_frame(value)
                initializing, self.state, self.last = False, '', time.monotonic()
                self.broadcast({'jsonrpc': '2.0', 'method': 'tof.frame', 'params': value})
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self.initialized, self.commanded = False, False
            self.state = str(exc) or type(exc).__name__
            print('ToF unavailable: '+self.state, flush=True)
            self.broadcast({'jsonrpc': '2.0', 'method': 'tof.unavailable',
                            'params': {'reason': self.state}})
        finally:
            if self.child and self.child.returncode is None:
                self.child.kill()
                await self.child.wait()

    async def run(self):
        import grp
        Path('/run/tofd').mkdir(exist_ok=True)
        path = Path(self.args.socket)
        if path.exists(): path.unlink()
        server = await asyncio.start_unix_server(self.subscriber, str(path))
        os.chmod(path, 0o660)
        os.chown(path, -1, grp.getgrnam('robot').gr_gid)
        stopped = asyncio.Event()
        loop = asyncio.get_running_loop()
        for signum in (signal.SIGTERM, signal.SIGINT):
            loop.add_signal_handler(signum, stopped.set)
        task = asyncio.create_task(self.sensor())
        activation = asyncio.create_task(self.activation())
        try:
            async with server: await stopped.wait()
        finally:
            task.cancel()
            activation.cancel()
            await asyncio.gather(task, activation, return_exceptions=True)
            path.unlink(missing_ok=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--worker', action='store_true')
    parser.add_argument('--sensor', choices=('VL53L5CX', 'VL53L7CX'), default='VL53L5CX')
    parser.add_argument('--bus', default='/dev/i2c-3')
    parser.add_argument('--lib', default='/usr/local/lib/microduck-tof/libtof_counts.so')
    parser.add_argument('--socket', default='/run/tofd/tof.sock')
    parser.add_argument('--hz', type=int, choices=range(1, 16), default=15)
    args = parser.parse_args()
    if args.worker: raise SystemExit(worker(args))
    asyncio.run(Server(args).run())
