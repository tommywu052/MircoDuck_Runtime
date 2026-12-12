"""Offline random duck cue, with a local timestamped head-motion notification."""
import asyncio
import json
import os
import random
import socket
import time

SOUNDS = ('chirp', 'greet', 'coo', 'inquire', 'peck', 'alarm', 'wheee')
SOCKET = '/home/arduino/ArduinoApps/xgoduck_runtime_arduino-9dc3678/data/joycon-reaction.sock'


def notify(packet):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
            sock.setblocking(False)
            sock.sendto(json.dumps(packet).encode(), os.environ.get('DUCK_REACTION_SOCKET', SOCKET))
        return True
    except OSError:
        return False  # Sound remains available while torque/runtime is off.


async def play(runtime, request, fresh, *, choose=random.choice, send=notify):
    import numpy as np
    from camera_sound import sound, speaker_gain
    generation = runtime.generation
    name = choose(SOUNDS)
    pcm = await asyncio.to_thread(sound, name)
    duration = max(1., len(pcm)/48000)
    pcm = pcm.ljust(round(duration*48000), b'\0')
    audible=np.frombuffer(speaker_gain(pcm,runtime.volume),dtype='<i2').astype(np.float32)/32768
    levels=[round(float(np.sqrt(np.mean(audible[i:i+960]**2))),5) for i in range(0,len(audible),960)]
    if runtime.streaming:
        await runtime.device.connect()
        await runtime.device.pause()
    if not fresh() or not runtime.still_current(generation):
        return
    packet = {**request, 'at': time.monotonic(), 'duration': duration,
              'axis': choose((1, 2, 3)), 'amplitude': choose((.12, .16, .20)), 'mouth_levels':levels,
              'streamed':runtime.streaming and hasattr(runtime.device,'play_stream')}
    runtime.reaction_status = {'sound': name, 'axis': packet['axis'], 'state': 'playing',
                               'motion_notified': send(packet)}
    try:
        # Existing chunked playback checks generation between chunks. This
        # watchdog also stops on HID loss without renewing motor heartbeats.
        playback = asyncio.create_task(runtime.play_pcm(pcm, generation, motion=False,
            on_envelope=lambda envelope:send({**request,'kind':'reaction_audio',**envelope})))
        try:
            while not playback.done():
                if not fresh() and runtime.still_current(generation):
                    runtime.generation += 1
                    runtime.changed.set()
                    send({**request, 'stop': True})
                await asyncio.wait((playback,), timeout=.04)
            await playback
            # Let queued I2S audio finish before re-enabling the microphone.
            while runtime.still_current(generation) and runtime.clock() < runtime.playback_until:
                if not fresh():
                    break
                await asyncio.sleep(.02)
        finally:
            if not playback.done():
                playback.cancel()
                await asyncio.gather(playback, return_exceptions=True)
        runtime.reaction_status['state'] = 'complete' if runtime.still_current(generation) else 'cancelled'
    except BaseException:
        runtime.reaction_status['state'] = 'failed'
        raise
    finally:
        send({**request, 'stop': True})
