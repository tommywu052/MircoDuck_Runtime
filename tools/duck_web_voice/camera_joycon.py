"""Local Joy-Con X wake button; consumes input without owning motor controls."""
import asyncio
import json
import logging
import math
import os
import socket
import stat
import time

LOG = logging.getLogger(__name__)
MAX_AGE = .25


class VoiceButton(asyncio.DatagramProtocol):
    def __init__(self, runtime, clock=time.monotonic):
        self.runtime, self.clock = runtime, clock
        self.session, self.seq, self.at = None, 0, None
        self.previous, self.ready = set(), False
        self.wakes, self.last_wake = 0, None
        self.reactions = 0
        self.reaction_token = None
        self.manual_seq = 0
        self.style_switches = 0

    def action_context(self):
        if not self.ready or self.at is None or not 0<=self.clock()-self.at<=MAX_AGE:
            return None
        return {'session':self.session,'manual_seq':self.manual_seq}

    def status(self):
        return {'button': 'X', 'fresh': self.at is not None and 0 <= self.clock()-self.at <= MAX_AGE,
                'ready': self.ready, 'wakes': self.wakes, 'last_wake_at': self.last_wake,
                'reaction_button': 'R', 'reactions': self.reactions,
                'style_buttons': 'SR + X', 'style_switches': self.style_switches,
                'style': getattr(self.runtime, 'style', None)}

    def datagram_received(self, data, addr):
        try:
            if len(data) > 4096:
                return
            packet = json.loads(data)
            session, seq, at = packet['session'], packet['seq'], packet['at']
            buttons = packet['frame']['buttons']
            if (not isinstance(session, str) or not 1 <= len(session) <= 64
                    or type(seq) is not int or seq < 1
                    or type(at) not in (int, float) or not math.isfinite(at)
                    or not 0 <= self.clock()-at <= MAX_AGE
                    or not isinstance(buttons, list) or len(buttons) > 16
                    or not all(isinstance(b, str) for b in buttons)):
                return
            if session == self.session and (seq <= self.seq or at < self.at):
                return
            if session != self.session or self.at is None or at-self.at > MAX_AGE:
                self.previous, self.ready = set(), False
                self.reaction_token = None
                self.manual_seq = 0
            self.session, self.seq, self.at = session, seq, at
            buttons = set(buttons)
            pressed = buttons-self.previous
            self.previous = buttons
            stick = packet['frame'].get('stick', [0, 0])
            if buttons or stick != [0,0] or packet.get('count',1)>4:
                self.manual_seq=seq
            if buttons-{'R', 'SL'} or stick != [0, 0] or packet.get('count', 1) > 4:
                self.reaction_token = None
            if packet.get('count', 1) > 4:
                self.ready = False
                return
            if not self.ready:
                self.ready = not buttons  # Reconnect with X held never wakes.
                return
            if buttons == {'SR', 'X'} and 'X' in pressed and stick == [0, 0]:
                self.runtime.toggle_voice_style()
                self.style_switches += 1
                return
            if buttons <= {'R', 'SL'} and 'R' in pressed and stick == [0, 0]:
                token = (session, seq)
                self.reaction_token = token
                fresh = lambda: (self.reaction_token == token and self.at is not None
                                 and 0 <= self.clock()-self.at <= MAX_AGE)
                if self.runtime.queue_reaction({'session': session, 'seq': seq}, fresh):
                    self.reactions += 1
                return
            if buttons != {'X'} or 'X' not in pressed:
                return  # No combos, auto-repeat, or release-of-other-key activation.
            if self.runtime.desired not in ('standby', 'disabled'):
                return  # Repeated presses do not interrupt an answer or calibration.
            self.runtime.command('wake')
            self.wakes += 1
            self.last_wake = time.time()
            LOG.info('Joy-Con X: head conversation wake requested')
        except (ValueError, TypeError, KeyError, OverflowError):
            return


async def joycon_lifecycle(app):
    runtime = app.get('camera_runtime')
    if runtime is None or os.name != 'posix':
        yield
        return
    path = runtime.directory/'joycon-voice.sock'
    transport = None
    try:
        if path.exists():
            if not stat.S_ISSOCK(path.lstat().st_mode):
                raise OSError('Voice socket path is occupied by a non-socket file')
            path.unlink()
        protocol = VoiceButton(runtime)
        runtime.voice_button=protocol
        transport, _ = await asyncio.get_running_loop().create_datagram_endpoint(
            lambda: protocol, family=socket.AF_UNIX, local_addr=str(path))
        path.chmod(0o600)
        app['camera_joycon'] = protocol
    except OSError as exc:
        LOG.warning('Joy-Con voice listener unavailable: %s', type(exc).__name__)
    try:
        yield
    finally:
        if transport:
            runtime.voice_button=None
            transport.close()
            path.unlink(missing_ok=True)
