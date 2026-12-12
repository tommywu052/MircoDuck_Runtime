"""Local pad proxy and leased voice intents; no direct servo/bus access."""
import argparse
import asyncio
import contextlib
import json
import os
from pathlib import Path
import selectors
import socket
import sys
import time

from motion_core import MotionCore, HEAD_KEYS, HEAD_LIMIT
from obstacle_guard import ObstacleGuard
from forward_assist import ForwardAssist
from voice_backup import VoiceBackup, ZERO
from autod_arbiter import AutodArbiter
from autod_button import AutodButton
from autod_voice import AutodVoice

ROOT = Path('/run/radxa-voice')
ROBOT = '/run/robotd.sock'
GROUND_REQUEST = Path('/var/lib/radxa-voice/ground-request.json')


def wire(value):
    return (json.dumps(value, separators=(',', ':'), allow_nan=False)+'\n').encode()


def notify(method, params):
    return {'jsonrpc': '2.0', 'method': method, 'params': params}


async def rpc(method, params):
    reader, writer = await asyncio.open_unix_connection(ROBOT)
    try:
        writer.write(wire({'jsonrpc': '2.0', 'id': 1, 'method': method, 'params': params}))
        await writer.drain()
        response = json.loads(await asyncio.wait_for(reader.readline(), 2))
        if 'error' in response:
            raise RuntimeError(response['error'].get('message', 'robot RPC failed'))
        return response.get('result', {})
    finally:
        writer.close()
        await writer.wait_closed()


class Agent:
    def __init__(self, dry_run=True, tof_avoidance=False, obstacle_v2=False):
        self.core = MotionCore()
        self.guard = ObstacleGuard(self.core.clock) if tof_avoidance else None
        if obstacle_v2:
            self.guard = ForwardAssist(self.core.clock)
            path = Path('/var/lib/radxa-voice/body-mask.json')
            if path.exists():
                self.guard.configure('monitor', json.loads(path.read_text()))
        self.ground_requested = False
        self.ground_method = 'plane'
        self.ground_sensor = None
        if isinstance(self.guard, ForwardAssist):
            try:
                preference=json.loads(GROUND_REQUEST.read_text())
                self.ground_requested = preference.get('enabled') is True
                self.ground_method=preference.get('method','plane')
                self.ground_sensor=preference.get('sensor')
            except (OSError, ValueError, TypeError, AttributeError):
                pass
            self.guard.ground_pending = self.ground_requested
            if self.ground_requested and self.ground_method=='kinematic' and self.ground_sensor in ('VL53L5CX','VL53L7CX'):
                from tof_kinematics import MODEL_ID
                self.guard.configure_ground(True,{'kind':'kinematic','sensor':self.ground_sensor,
                    'model_id':MODEL_ID,'head_reference':[0.]*4,'tolerance_mm':20})
        self.tof_state = "initializing"
        self.pad_signature = None
        self.dry_run = dry_run
        self.owner = None
        self.peer_count = 0
        self.sequence_tasks = set()
        self.detached_overlay = False
        self.voice_was_driving = False
        self.pad_upstream = None
        self.autod = AutodArbiter(self)
        self.pad_body_active=False
        self.autod_button=AutodButton(self)
        self.autod_voice=AutodVoice(self)

    def detached_commands(self):
        """A separate, explicit wake lease permits zero-idle locomotion without a pad."""
        core = self.core
        if self.autod.check():return []
        if self.dry_run:
            return []
        if core.voice_preparing:
            if not core.voice_prepare_error(core.voice_context,recovery=True):
                self.voice_was_driving = True
                return [notify('robot.move', dict(ZERO))]
            core.suspend_voice('站姿準備暫停；語音備用資格保留')
        if core.pad:
            self.voice_was_driving = False
            self.detached_overlay = False
            return []
        commands = []
        if core.voice_ready:
            error = core.voice_prepare_error(core.voice_context)
            if error:
                core.suspend_voice(error)
                core.cancel(error)
            else:
                self.voice_was_driving = True
                # Native skills own their gait. Never overwrite them with a voice twist.
                if core.clock() < core.skill_until:
                    return []
                error = core.gate(core.voice_context, moving=bool(core.plan and core.plan['action'] == 'move'))
                if error:
                    core.suspend_voice(error)
                    core.cancel(error)
                else:
                    overlay = core.overlay()
                    requested = dict((overlay or {}).get('twist') or ZERO)
                    filtered = requested
                    if self.guard:
                        head = core.robot.get('head')
                        forward = (isinstance(head, list) and len(head) == 4
                                   and all(type(v) in (int, float) and abs(v) <= .2 for v in head))
                        options = dict(allowed=True, head_forward=forward, manual_changed=False)
                        if isinstance(self.guard, ForwardAssist):
                            self.guard.head_command = head
                            options['autonomous'] = True
                        filtered = self.guard.filter(requested, **options)
                        if filtered != requested and core.plan and (requested.get('vx',0)>.001 and filtered.get('vx',0)<=.001):
                            core.cancel('避障：'+self.guard.status().get('message', '前方停止'))
                    commands.append(notify('robot.move', filtered))
                    if overlay:
                        if core.plan: core.plan['outputs'] += 1
                        commands.extend([notify('robot.head', overlay['head']),
                                         notify('robot.mouth', {'open': overlay['mouth']})])
                    return commands
        if self.voice_was_driving:
            self.voice_was_driving = False
            commands.append(notify('robot.move', dict(ZERO)))
        if core.had_overlay:
            self.detached_overlay = True
            core.had_overlay = False
        overlay = core.overlay()
        if overlay is not None and overlay['twist'] is None:
            self.detached_overlay = True
            if core.plan:
                core.plan['outputs'] += 1
            return commands+[notify('robot.head', overlay['head']), notify('robot.mouth', {'open': overlay['mouth']})]
        if self.detached_overlay:
            self.detached_overlay = False
            safety = core.robot.get('safety', {})
            if (core.clock()-core.robot_at <= .5 and core.robot.get('policy') in ('walk', 'stand', 'sit')
                    and core.clock() >= core.skill_until
                    and not any(safety.get(k) for k in ('fallen', 'limp', 'stand_recovery'))):
                return commands+[notify('robot.head', dict.fromkeys(HEAD_KEYS, 0.)), notify('robot.mouth', {'open': 0.})]
        return commands

    async def expression_stream(self):
        writer = None
        try:
            while True:
                # Opening a socket can yield; evaluate ownership and guards afterwards.
                if (not self.core.pad or self.core.voice_preparing) and not self.dry_run and writer is None:
                    try:
                        _, writer = await asyncio.open_unix_connection(ROBOT)
                    except OSError:
                        await asyncio.sleep(.5)
                        continue
                commands = self.detached_commands()
                if commands and writer:
                    try:
                        writer.write(b''.join(wire(command) for command in commands))
                        await asyncio.wait_for(writer.drain(), .1)
                    except (OSError, TimeoutError):
                        writer.close()
                        writer = None
                        self.core.cancel('head output connection lost')
                        self.core.suspend_voice('motor output connection lost')
                if self.core.pad and not self.core.voice_preparing and writer:
                    writer.close()
                    writer = None
                await asyncio.sleep(.02)
        finally:
            if writer:
                writer.close()

    def store_ground_request(self, enabled, method=None, sensor=None):
        method=method or self.ground_method
        sensor=sensor or self.ground_sensor
        if (enabled,method,sensor)==(self.ground_requested,self.ground_method,self.ground_sensor): return
        temporary = GROUND_REQUEST.with_suffix('.tmp')
        temporary.write_text(json.dumps({'enabled': enabled,'method':method,'sensor':sensor}))
        temporary.replace(GROUND_REQUEST)
        self.ground_requested = enabled
        self.ground_method,self.ground_sensor=method,sensor

    def obstacle_status(self):
        if not self.guard: return {'enabled': False}
        result = self.guard.status()
        result['acquisition'] = self.tof_state
        result['ground_requested'] = self.ground_requested
        if self.tof_state == 'standby':
            result['message'] = 'ToF 已初始化待機；切至避障輔助才開始量測'
        return result

    async def tof_activation(self):
        """Initialize at boot; acquire depth only while avoidance assist is selected."""
        if not self.guard: return
        while True:
            writer = None
            try:
                reader, writer = await asyncio.open_unix_connection('/run/tofd/tof.sock')
                writer.write(wire({'jsonrpc': '2.0', 'id': 1, 'method': 'tof.set_active',
                                  'params': {'active': self.guard.mode == 'assist'}}))
                await writer.drain()
                await asyncio.wait_for(reader.readline(), 1)
            except (OSError, TimeoutError, ConnectionError):
                pass
            finally:
                if writer:
                    writer.close()
                    with contextlib.suppress(OSError): await writer.wait_closed()
            await asyncio.sleep(1)

    async def tof_stream(self):
        if not self.guard:
            return
        while True:
            writer = None
            try:
                reader, writer = await asyncio.open_unix_connection('/run/tofd/tof.sock')
                self.guard.seq = None  # New daemon connection may restart its sequence.
                writer.write(wire({'jsonrpc': '2.0', 'id': 1, 'method': 'tof.stream', 'params': {}}))
                await writer.drain()
                while True:
                    try:
                        line = await asyncio.wait_for(reader.readline(), .5)
                    except TimeoutError:
                        if self.guard.mode == "assist": self.guard.unavailable()
                        continue
                    if not line:
                        raise ConnectionError('ToF closed')
                    value = json.loads(line)
                    if value.get('method') == 'tof.frame':
                        self.tof_state = 'ranging'
                        self.guard.accept(value['params'])
                    elif isinstance(self.guard, ForwardAssist) and 'result' in value:
                        self.guard.sensor = value['result'].get('sensor')
                        self.tof_state = ('standby' if value['result'].get('initialized') and not value['result'].get('ranging') else 'initializing')
                        if not self.guard.sensor and not value['result'].get('initialized'):
                            raise ValueError('ToF daemon still initializing')
                    elif value.get('method') == 'tof.unavailable':
                        self.tof_state = 'standby' if value.get('params', {}).get('reason') == 'standby' else 'unavailable'
                        self.guard.unavailable()
                    elif 'error' in value:
                        raise ValueError('ToF unavailable')
            except (OSError, ValueError, KeyError, TypeError, ConnectionError, TimeoutError):
                self.tof_state = 'unavailable'
                self.guard.unavailable()
            finally:
                if writer:
                    writer.close()
                    with contextlib.suppress(OSError):
                        await writer.wait_closed()
            await asyncio.sleep(.5)

    def merge_pad(self, packet):
        was_autonomous=self.autod.owner is not None
        if packet.get('method')=='robot.pose':self.pad_body_active=bool((packet.get('params') or {}).get('active'))
        if self.autod.filter_pad(packet):
            self.core.pad_at=self.core.clock()
            return []
        if was_autonomous and self.autod.owner is None:
            self.autod_button.clear();self.autod_button.blocked_until=self.core.clock()+1.
        if isinstance(self.guard, ForwardAssist):
            last = self.guard.last
            self.core.suppress_speech_head = (self.guard.mode == 'assist'
                and self.core.clock()-last.get('command_at', -1e9) < .35
                and last.get('requested', {}).get('vx', 0) > .001)
        autonomous = bool(self.core.plan and self.core.plan.get('action') == 'move')
        output = self._merge_pad(packet)
        guard, core = self.guard, self.core
        if not guard:
            return output
        if packet.get('method') in ('robot.stop', 'robot.relax', 'robot.enable', 'robot.init', 'robot.do', 'robot.setMode'):
            guard.cancel()
        for i, command in enumerate(output):
            if command.get('method') != 'robot.move':
                continue
            signature = (tuple(sorted(core.axes.items())), tuple(sorted(core.buttons)))
            changed = self.pad_signature is not None and signature != self.pad_signature
            self.pad_signature = signature
            safety = core.robot.get('safety', {})
            allowed = (core.pad and core.pad_ready and core.clock()-core.robot_at <= .5
                       and core.robot.get('policy') in ('walk', 'stand')
                       and not any(safety.get(k) for k in ('fallen', 'limp', 'stand_recovery'))
                       and core.clock() >= core.skill_until)
            head = core.robot.get('head')
            head_forward = (isinstance(head, list) and len(head) == 4
                            and all(type(v) in (int, float) and abs(v) <= .2 for v in head))
            requested = command.get('params', {})
            if isinstance(guard, ForwardAssist):
                guard.head_command = list(head) if isinstance(head, list) else None
                head_forward = head_forward and core.clock()-core.robot_at <= .5
                filtered = guard.filter(requested, allowed=allowed, head_forward=head_forward,
                                        manual_changed=changed, autonomous=autonomous)
            else:
                filtered = guard.filter(requested, allowed=allowed, head_forward=head_forward, manual_changed=changed)
            if filtered != {k: requested.get(k, 0.) for k in filtered}:
                if (core.plan and core.plan.get('action') == 'move'
                    and (not allowed or requested.get('vx',0)>.001 and filtered.get('vx',0)<=.001)):
                    if isinstance(guard, ForwardAssist):
                        prefix='感測暫停：' if guard.last.get('level')=='unknown' else '避障：'
                        core.cancel(prefix+guard.last.get('message', guard.reason))
                    else:core.cancel('ToF obstacle protection')
                if not self.dry_run:
                    output[i] = {**command, 'params': {**requested, **filtered}}
        return output

    async def finish_sit_sequence(self, action_id, context):
        """Follow observed backoff with one native toggle; never retry or enable torque."""
        core = self.core
        try:
            while core.sit_sequence_id == action_id and core.plan:
                if core.gate(context, moving=True):
                    core.cancel('sit sequence interrupted')
                    return
                await asyncio.sleep(.01)
            # Allow the original pad's next zero-twist frame through before toggling.
            await asyncio.sleep(.025)
            if core.sit_sequence_id != action_id:
                return
            result = core.last_result
            if (core.gate(context, moving=True) or result.get('action_id') != action_id
                    or result.get('state') != 'motion_observed'
                    or not result.get('evidence', {}).get('backward_seen')):
                core.sit_sequence_id = None
                core.last_result = {**result, 'ok': False, 'state': 'not_observed',
                                    'message': '未確認後退完成，未送出坐下。'}
                return
            evidence = result.get('evidence', {})
            core.sit_sequence_id = None
            core.skill_until = core.clock()+4.5
            reply = await rpc('robot.do', {'skill': 'sit_toggle'})
            accepted = bool(reply.get('accepted'))
            if not accepted:
                core.skill_until = 0
            core.last_result = {'ok': accepted, 'action_id': action_id,
                'state': 'native_requested' if accepted else 'rejected', 'phase': 'sitting',
                'evidence': evidence, 'message': '後退已回報，已請求坐下，姿勢待實測。' if accepted
                    else reply.get('reason', '原控制器拒絕坐下')}
        except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
            core.sit_sequence_id = None
            core.skill_until = 0
            core.last_result = {'ok': False, 'action_id': action_id, 'state': 'error', 'error': str(exc)[:160]}

    async def state_stream(self):
        temperature_at = 0.
        while True:
            writer = None
            try:
                reader, writer = await asyncio.open_unix_connection(ROBOT)
                writer.write(wire({'jsonrpc': '2.0', 'id': 1, 'method': 'robot.subscribe', 'params': {'hz': 20}}))
                await writer.drain()
                while line := await reader.readline():
                    value = json.loads(line)
                    if value.get('method') == 'robot.state':
                        if time.monotonic()-temperature_at >= 1:
                            try:
                                self.core.board_temp_c = int(Path('/sys/class/thermal/thermal_zone0/temp').read_text())/1000
                                temperature_at = time.monotonic()
                            except (OSError, ValueError):
                                self.core.board_temp_c = None
                        self.core.update_robot(value['params'])
                        if (isinstance(self.guard,ForwardAssist)
                            and self.guard.ground.enabled and self.guard.ground.model
                            and self.guard.ground.model['kind']=='kinematic'):
                            self.guard.ground.update_pose(value['params'])
            except (OSError, ValueError, ConnectionError):
                pass
            finally:
                self.core.cancel('robot state stream lost')
                if writer:
                    writer.close()
            await asyncio.sleep(1)

    def handle_pad_report(self,report):
        before=self.core.event_id
        context=self.core.context();was_autonomous=self.autod.owner is not None
        self.core.pad_report(report)
        if report.get('report') in ('attached','detached'):
            if report.get('report')=='detached':self.pad_body_active=False
            self.autod.pad_lifecycle(context)
        self.autod_button.report(report,was_autonomous)
        self.autod.check()
        for event in self.core.events:
            if event['id']<=before or event['kind']!='obstacle_toggle':continue
            if not isinstance(self.guard,ForwardAssist):
                event.update(kind='obstacle_mode',mode=None,error='板端未啟用避障介面');continue
            mode='monitor' if self.guard.mode=='assist' else 'assist'
            self.guard.configure(mode,self.guard.mask)
            self.core.obstacle_chord_notice='已切換至'+('監看' if mode=='monitor' else '避障輔助')
            event.update(kind='obstacle_mode',mode=mode)

    async def pad_stream(self):
        while True:
            writer = None
            try:
                reader, writer = await asyncio.open_unix_connection('/run/padd/pad.sock')
                writer.write(wire({'jsonrpc': '2.0', 'id': 1, 'method': 'pad.input', 'params': {}}))
                await writer.drain()
                while line := await reader.readline():
                    value = json.loads(line)
                    if value.get('method') == 'pad.report':
                        self.handle_pad_report(value['params'])
            except (OSError, ValueError, ConnectionError):
                pass
            finally:
                self.handle_pad_report({'report': 'detached'})
                if writer:
                    writer.close()
            await asyncio.sleep(.5)

    def _merge_pad(self, packet):
        core = self.core
        core.pad_at = core.clock()
        method, params = packet.get('method'), packet.get('params', {})
        if method == 'robot.head':
            core.base_head = {k: params.get(k, 0.) for k in HEAD_KEYS}
            core.last_pad_head = core.clock()
        if method == 'robot.pose':
            core.last_pad_pose = core.clock()
        manual = ((method == 'robot.move' and any(abs(params.get(k, 0)) > .001 for k in ('vx', 'vy', 'vyaw')))
                  or (method == 'robot.head' and any(abs(v) > .02 for v in core.base_head.values()))
                  or (method == 'robot.mouth' and params.get('open', 0) > .03)
                  or (method == 'robot.pose' and any(abs(params.get(k, 0)) > .001 for k in ('z', 'roll', 'pitch')))
                  or method in ('robot.enable', 'robot.init', 'robot.relax', 'robot.do', 'robot.stop', 'robot.setMode'))
        if manual:
            if core.voice_ready or core.voice_preparing:
                core.disarm_voice('manual intent')
            core.manual_seq += 1
            core.cancel('manual intent')
        if not core.plan and not core.envelopes and not core.had_overlay:
            return [packet]
        overlay = core.overlay()
        output = [packet]
        if self.dry_run:
            return output
        if overlay:
            if core.plan and method in ('robot.move', 'robot.head', 'robot.mouth'):
                core.plan['outputs'] += 1
            if method == 'robot.mouth':
                output[0] = {**packet, 'params': {'open': overlay['mouth']}}
                if core.clock()-core.last_pad_head > .1:
                    output.append(notify('robot.head', overlay['head']))
            elif method == 'robot.head':
                output[0] = {**packet, 'params': {k: max(-HEAD_LIMIT, min(HEAD_LIMIT, params.get(k, 0)+overlay['head'][k])) for k in HEAD_KEYS}}
            elif method == 'robot.move' and overlay['twist'] is not None:
                output[0] = {**packet, 'params': overlay['twist']}
            core.had_overlay = True
        elif core.had_overlay:
            # One restoration, then the original pad alone owns every command.
            # Never zero a moving hand command or refresh the locomotion deadman.
            if method == 'robot.mouth':
                output.append(notify('robot.head', core.base_head))
                core.had_overlay = False
        return output

    async def proxy(self, reader, writer):
        upstream = None
        robot_reader = None
        tasks = []
        if self.peer_count:
            writer.close()
            return
        self.peer_count += 1

        def disconnected():
            nonlocal upstream
            old, upstream = upstream, None
            # Clear availability before revoking: reset cannot write a dead socket.
            self.pad_upstream = None
            self.autod.disconnected()
            self.core.pad_at = -1e9
            self.core.cancel('pad proxy disconnected')
            if old:
                old.close()

        async def responses():
            nonlocal upstream, robot_reader
            while True:
                try:
                    if upstream is None:
                        robot_reader, upstream = await asyncio.open_unix_connection(ROBOT)
                        self.pad_upstream = upstream
                    while line := await robot_reader.readline():
                        if self.autod.response(json.loads(line)):
                            continue
                        writer.write(line)
                        await writer.drain()
                except OSError:
                    pass
                finally:
                    disconnected()
                # padd may never read while idle. Keep its stream and reconnect
                # robotd ourselves; the request pump drops input during this gap.
                await asyncio.sleep(.25)

        async def requests():
            while line := await reader.readline():
                packet = json.loads(line)
                target = upstream
                if target is None:
                    if 'id' in packet:
                        writer.write(wire({'jsonrpc':'2.0','id':packet['id'],
                            'error':{'code':-32000,'message':'robotd_disconnected'}}))
                        await writer.drain()
                    continue
                output = self.merge_pad(packet)
                if not output and 'id' in packet:
                    writer.write(wire({'jsonrpc':'2.0','id':packet['id'],'result':{'accepted':True,'reason':'neutral_pad_during_autod'}}))
                    await writer.drain()
                try:
                    if len(output) == 1 and output[0] is packet:
                        target.write(line)
                    else:
                        for result in output:
                            target.write(wire(result))
                    await target.drain()
                except OSError:
                    # Closing the broken upstream wakes responses() and its retry.
                    target.close()

        try:
            try:
                robot_reader, upstream = await asyncio.open_unix_connection(ROBOT)
                self.pad_upstream = upstream
            except OSError:
                pass
            tasks = [asyncio.create_task(responses()), asyncio.create_task(requests())]
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
        except (OSError, ValueError, ConnectionError):
            pass
        finally:
            if self.autod.owner is not None:
                with contextlib.suppress(OSError):
                    self.autod.reset()
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            disconnected()
            self.peer_count -= 1
            writer.close()

    async def control(self, reader, writer):
        token = object()
        try:
            while line := await reader.readline():
                packet = {}
                try:
                    packet = json.loads(line)
                    if not isinstance(packet, dict):
                        packet = {}
                        raise ValueError('Expected object')
                    kind = packet.get('kind')
                    core = self.core
                    if kind == 'status':
                        result = {'ok': True, **core.status(), 'dry_run': self.dry_run, 'motion_revision': 17,
                                  'autod_protocol': 3, 'autod_active': self.autod.check(), 'autod_voice_supported': True,
                                  'obstacle': self.obstacle_status()}
                    elif self.owner is not None and self.owner is not token and core.clock()-core.lease_at <= .6:
                        result = {'ok': False, 'error': '另一個 PC 連線正在持有語音租約'}
                    elif kind == 'lease':
                        if self.owner is not token and (core.voice_ready or core.voice_preparing):
                            core.suspend_voice('PC 控制連線已更換；語音備用資格保留')
                            core.cancel('PC 控制連線已更換')
                        self.owner = token
                        core.lease_at = core.clock()
                        result = {'ok': True, **core.status(packet.get('after_event', 0)),
                                  'dry_run': self.dry_run, 'motion_revision': 17,
                                  'autod_protocol': 3, 'autod_active': self.autod.check(), 'autod_voice_supported': True,
                                  'obstacle': self.obstacle_status()}
                    elif self.owner is not token or core.clock()-core.lease_at > .6:
                        result = {'ok': False, 'error': '先取得有效租約'}
                    elif kind == 'autod_control':
                        result = await self.autod_voice.execute(packet.get('mode'),packet.get('context'))
                    elif self.autod.check() and kind not in ('action','cancel','voice_release','camera_release'):
                        result = {'ok':False,'error':'自主展示中；先停止展示再啟用語音動作'}
                    elif kind == 'camera_pose':
                        result = ({'ok': False, 'error': '驗證模式不轉頭取像'} if self.dry_run else
                                  core.camera_pose(packet.get('direction'), packet.get('context'), packet.get('pose_id')))
                    elif kind == 'camera_release':
                        result = core.release_camera(packet.get('pose_id'))
                    elif kind == 'speech':
                        result = core.speech(packet)
                    elif kind == 'voice_ready':
                        backup = VoiceBackup(core, rpc, self.dry_run)
                        result = backup.begin(packet.get('context'), packet.get('preparation_id'))
                        if result.get('ok') and result.get('state') == 'preparing' and not result.get('duplicate'):
                            task = asyncio.create_task(backup.run(core.voice_epoch))
                            self.sequence_tasks.add(task)
                            task.add_done_callback(self.sequence_tasks.discard)
                    elif kind == 'voice_release':
                        if packet.get('scope')!='voice':self.autod.revoke('manual_takeover')
                        if packet.get('preparation_id') in (None, core.voice_preparation_id):
                            core.suspend_voice('語音動作已暫停，備用資格保留')
                            core.cancel('語音動作已暫停')
                        result = {'ok': True}
                    elif kind == 'ground_plane_wait':
                        if not isinstance(self.guard, ForwardAssist):raise ValueError('板端尚未部署平面高度判斷')
                        if core.plan or not core.neutral():raise ValueError('停止動作並回中後才能重新估計地面')
                        self.store_ground_request(True,'plane',self.guard.sensor)
                        self.guard.configure_ground(False)
                        self.guard.ground_pending=True
                        result={'ok':True,'obstacle':self.guard.status()}
                    elif kind == 'ground_plane_update':
                        if not isinstance(self.guard, ForwardAssist):raise ValueError('板端尚未部署平面高度判斷')
                        from ground_filter import GroundExclusion
                        model=GroundExclusion.validated(packet.get('model'))
                        if model['kind']!='plane' or not model.get('tracked'):raise ValueError('需為即時平面模型')
                        if packet.get('mask')!=self.guard.mask:raise ValueError('地面模型與機身遮罩不同')
                        head=core.robot.get('head')
                        if (self.guard.sensor!=model['sensor'] or not isinstance(head,list) or len(head)!=4
                            or max(abs(a-b) for a,b in zip(head,model['head_reference']))>.03):
                            raise ValueError('頭部／感測器已改變，需停止後重新估計地面')
                        if self.guard.ground.enabled and (self.guard.ground.model or {}).get('tracked'):
                            self.guard.ground.renew_plane(model)
                        else:
                            if core.plan or not core.neutral():raise ValueError('首次啟用平面需先停止動作並回中')
                            self.guard.head_command=head
                            self.guard.configure_ground(True,model)
                        result={'ok':True,'obstacle':self.guard.status()}
                    elif kind == 'ground_config':
                        if not isinstance(self.guard, ForwardAssist):
                            raise ValueError('板端尚未部署地面排除')
                        enabled=packet.get('enabled')
                        if core.plan or not core.neutral():
                            raise ValueError('請先停止語音動作並將搖桿回中')
                        self.guard.head_command=core.robot.get('head')
                        model=packet.get('model')
                        self.guard.configure_ground(enabled,model)
                        self.store_ground_request(enabled,model.get('kind') if isinstance(model,dict) else None,self.guard.sensor)
                        result={'ok':True,'obstacle':self.guard.status()}
                    elif kind == 'obstacle_config':
                        if not isinstance(self.guard, ForwardAssist):
                            raise ValueError('板端尚未部署避障 v2')
                        mode = packet.get('mode', self.guard.mode)
                        if mode != 'off' and (core.plan or not core.status().get('neutral')):
                            raise ValueError('請先停止語音動作、搖桿回中，再切換避障設定')
                        mask = packet.get('mask', self.guard.mask)
                        self.guard.configure(mode, mask)
                        path = Path('/var/lib/radxa-voice/body-mask.json')
                        if path.parent.exists():
                            temporary = path.with_suffix('.tmp')
                            temporary.write_text(json.dumps(self.guard.mask))
                            temporary.replace(path)
                        result = {'ok': True, 'obstacle': self.guard.status()}
                    elif kind == 'cancel':
                        if packet.get('scope')!='voice':self.autod.revoke('manual_takeover')
                        if self.guard:
                            self.guard.cancel()
                        core.cancel('PC cancelled')
                        result = {'ok': True}
                    elif kind == 'action':
                        if (packet.get('args') or {}).get('action')!='status':self.autod.revoke('manual_takeover')
                        if self.guard and (packet.get('args') or {}).get('action') == 'stop':
                            self.guard.cancel()
                        result = core.action(packet.get('args'), packet.get('context'))
                        if self.guard and (packet.get('args') or {}).get('action') == 'status':
                            result['obstacle'] = self.guard.status()
                        sequence = result.pop('sit_sequence', None)
                        if sequence:
                            if self.dry_run:
                                core.cancel('dry-run sit sequence')
                                result = {'ok': False, 'state': 'dry_run', 'error': '驗證模式未送出坐下流程。'}
                            else:
                                task = asyncio.create_task(self.finish_sit_sequence(sequence, packet.get('context')))
                                self.sequence_tasks.add(task)
                                task.add_done_callback(self.sequence_tasks.discard)
                        native = result.pop('native_skill', None)
                        if native and self.dry_run:
                            core.skill_until = 0
                            result = {'ok': False, 'state': 'dry_run', 'error': '驗證模式未送出原生動作。'}
                        if native and not self.dry_run:
                            reply = await rpc('robot.do', {'skill': native})
                            if not reply.get('accepted'):
                                core.skill_until = 0
                                result = {'ok': False, 'error': reply.get('reason', '原控制器拒絕動作')}
                    else:
                        result = {'ok': False, 'error': 'Unknown voice operation'}
                except (ValueError, TypeError, KeyError, OSError, RuntimeError) as exc:
                    result = {'ok': False, 'error': str(exc)[:160]}
                writer.write(wire({**result, 'id': packet.get('id')}))
                await writer.drain()
        except (OSError, ValueError, ConnectionError):
            pass
        finally:
            if self.owner is token:
                self.owner = None
                self.core.lease_at = -1e9
                self.core.suspend_voice('PC connection lost')
                self.core.cancel('PC connection lost')
            writer.close()


async def serve(dry_run, tof_avoidance=False, obstacle_v2=False):
    ROOT.mkdir(exist_ok=True, parents=True)
    for path in (ROOT/'robot.sock', ROOT/'control.sock', ROOT/'autod.sock'):
        if path.exists():
            if not path.is_socket():
                raise RuntimeError('Socket path occupied')
            path.unlink()
    agent = Agent(dry_run, tof_avoidance, obstacle_v2)
    proxy = await asyncio.start_unix_server(agent.proxy, str(ROOT/'robot.sock'))
    control = await asyncio.start_unix_server(agent.control, str(ROOT/'control.sock'))
    autonomous = await asyncio.start_unix_server(agent.autod.client, str(ROOT/'autod.sock'))
    for name in ('robot.sock', 'control.sock', 'autod.sock'):
        (ROOT/name).chmod(0o660)
    async with proxy, control, autonomous:
        await asyncio.gather(proxy.serve_forever(), control.serve_forever(), autonomous.serve_forever(), agent.autod.watchdog(), agent.autod_button.run(), agent.state_stream(), agent.pad_stream(), agent.tof_stream(), agent.tof_activation(), agent.expression_stream())


def stdio():
    # Dedicated SSH channel; only JSON lines reach stdout.
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.connect(str(ROOT/'control.sock'))
        selector = selectors.DefaultSelector()
        selector.register(sys.stdin.buffer, selectors.EVENT_READ, 'stdin')
        selector.register(sock, selectors.EVENT_READ, 'socket')
        while True:
            for key, _ in selector.select():
                if key.data == 'stdin':
                    data = os.read(sys.stdin.fileno(), 16384)
                    if not data:
                        return
                    sock.sendall(data)
                else:
                    data = sock.recv(16384)
                    if not data:
                        return
                    sys.stdout.buffer.write(data)
                    sys.stdout.buffer.flush()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--stdio', action='store_true')
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--tof-avoidance', action='store_true')
    parser.add_argument('--obstacle-v2', action='store_true')
    args = parser.parse_args()
    if args.stdio:
        stdio()
    else:
        asyncio.run(serve(dry_run=not args.live, tof_avoidance=args.tof_avoidance, obstacle_v2=args.obstacle_v2))
