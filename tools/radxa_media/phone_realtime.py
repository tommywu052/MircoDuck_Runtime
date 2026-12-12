"""Stream browser PCM directly to Azure Realtime, without an ASR/TTS detour."""
import asyncio
import time


async def stream_turn(cloud, queue, current, on_audio):
    cloud.phone_current = current
    try:
        async with asyncio.timeout(90):
            await cloud.connect()
            await cloud.conn.input_audio_buffer.clear()
            while (pcm := await queue.get()) is not None:
                if not current():
                    raise asyncio.CancelledError
                await cloud.append_audio(pcm)
            if not current():
                raise asyncio.CancelledError
            started = time.monotonic()
            await cloud.conn.input_audio_buffer.commit()
            await cloud.create_answer(False)
            return await cloud.receive_response(started, on_audio)
    except BaseException as error:
        if isinstance(error, StopAsyncIteration):
            # SDK iteration ends silently on a normal WebSocket close. Capture
            # numeric close evidence before close() clears the connection.
            transport = getattr(getattr(cloud, 'conn', None), '_connection', None)
            protocol = getattr(transport, 'protocol', None)
            received = getattr(protocol, 'close_rcvd', None)
            sent = getattr(protocol, 'close_sent', None)
            error.stream_close = {
                'received_code':getattr(received, 'code', None),
                'sent_code':getattr(sent, 'code', None),
                'remote_closed_first':getattr(protocol, 'close_rcvd_then_sent', None),
            }
        # Drop the cancelled response, pending tool receipts and unplayed
        # assistant context together. Never replay them into the next turn.
        await cloud.close()
        raise
    finally:
        cloud.phone_current = None
