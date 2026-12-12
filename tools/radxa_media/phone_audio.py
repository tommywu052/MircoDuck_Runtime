"""Bounded 24 kHz mono PCM phone turns, using the existing cloud and Duck speaker."""
import asyncio
from aiohttp import web


def voice_turn_active(runtime):
    """Phone input has a per-turn lease while the board microphone stays off."""
    if runtime.desired == 'awake':
        return True
    return (runtime.desired == 'disabled'
            and getattr(runtime, 'phone_turn_generation', None) is not None
            and runtime.phone_turn_generation == runtime.generation
            and not getattr(runtime, 'closed', False)
            and not runtime.changed.is_set())


async def phone_audio(request):
    from app import require_native_origin, disable_capture
    from camera_sound import BoardPlayer
    require_native_origin(request)
    if request.content_type != 'application/octet-stream':
        raise web.HTTPUnsupportedMediaType(text='需要 24 kHz 單聲道 PCM16')
    pcm = await request.read()
    if not 4800 <= len(pcm) <= 720000 or len(pcm) % 2:
        raise web.HTTPBadRequest(text='錄音需為 0.1–15 秒 PCM16')
    lock = request.app['sound_lock']
    if lock.locked():
        raise web.HTTPConflict(text='小鴨正在處理另一段音訊')
    runtime = request.app.get('camera_runtime')
    if not runtime:
        raise web.HTTPServiceUnavailable(text='語音服務尚未準備完成')
    async with lock:
        await disable_capture(request.app)
        runtime.capture_action_context()
        runtime.phase = 'thinking'
        player = BoardPlayer(runtime)
        runtime.player = player
        generation = runtime.generation
        runtime.phone_turn_generation = generation
        original_guard = getattr(runtime.cloud, 'generation_guard', None)
        original_drain = getattr(runtime.cloud, 'drain_audio', None)
        drained = False

        async def finish_once():
            nonlocal drained
            if not drained:
                drained = True
                await player.finish()

        # Phone turns deliberately keep ALSA capture disabled. Hub's normal
        # guard requires an awake board mic, so give only this turn its lease.
        if original_guard is not None:
            runtime.cloud.generation_guard = lambda: lambda: (
                runtime.still_current(generation) and runtime.desired == 'disabled'
                and not runtime.changed.is_set())
        if original_drain is not None:
            runtime.cloud.drain_audio = finish_once
        try:
            async with asyncio.timeout(90):
                result = await runtime.interruptible(runtime.cloud.turn(pcm, None, on_audio=player.feed))
                await finish_once()
            user, reply = result.get('user_text', ''), result.get('assistant_text', '')
            if user: runtime.event('user', user)
            if reply: runtime.event('assistant', reply)
            return web.json_response({'ok': True, 'user_text': user, 'assistant_text': reply,
                                      'speaker': 'duck'})
        except asyncio.CancelledError:
            raise
        except Exception:
            raise web.HTTPBadGateway(text='語音回合未完成，請重試') from None
        finally:
            runtime.phone_turn_generation = None
            await player.close()
            runtime.player = None
            await runtime.cloud.close()
            if original_guard is not None:
                runtime.cloud.generation_guard = original_guard
            if original_drain is not None:
                runtime.cloud.drain_audio = original_drain
            runtime.phase = 'idle'


def install(app):
    from mouth_hold import mouth_hold
    from phone_stream import phone_stream
    app.router.add_post('/native/phone-audio', phone_audio)
    app.router.add_get('/native/mouth-hold', mouth_hold)
    app.router.add_get('/native/phone-stream', phone_stream)
