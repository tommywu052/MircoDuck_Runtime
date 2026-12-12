"""Keep the I2S send window full across DSP/cloud chunk boundaries."""
import asyncio
import time


async def play_frames(device, source, on_submit, current):
    queue = asyncio.Queue(maxsize=8)  # At most 640 ms prepared, 320 ms submitted.
    stop = asyncio.Event()
    metrics = device.stream_metrics = {'source_starvations':0, 'source_wait_max_ms':0., 'ack_wait_max_ms':0.}

    async def prepare():
        buffer = bytearray()
        try:
            async for piece in source:
                if stop.is_set() or not current():
                    break
                buffer.extend(piece)
                while len(buffer) >= device.frame_bytes:
                    await queue.put(bytes(buffer[:device.frame_bytes]))
                    del buffer[:device.frame_bytes]
            if buffer and not stop.is_set() and current():
                await queue.put(bytes(buffer))
            await queue.put(None)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            await queue.put(exc)

    producer = asyncio.create_task(prepare())

    async def transmit():
        pending, ended = 0, False
        submitted_any = False
        try:
            while pending or not ended:
                if stop.is_set() or not current():
                    ended = True
                while not ended and pending < device.playback_window:
                    # Drain ACKs while awaiting new cloud data; do not force a
                    # drain merely because a rendered piece ended.
                    if queue.empty() and pending:
                        break
                    waiting = time.monotonic()
                    piece = await queue.get()
                    elapsed = (time.monotonic()-waiting)*1000
                    if submitted_any and piece is not None and not isinstance(piece,Exception) and not pending and elapsed>20:
                        metrics['source_starvations'] += 1
                        metrics['source_wait_max_ms'] = round(max(metrics['source_wait_max_ms'],elapsed),1)
                    if stop.is_set() or not current() or piece is None:
                        ended = True
                        break
                    if isinstance(piece, Exception):
                        raise piece
                    await device.ws.send_bytes(piece)
                    submitted_any = True
                    pending += 1
                    await on_submit(piece)
                if pending:
                    waiting = time.monotonic()
                    if await device.wait_queue(device.ack, 4) != 'played':
                        raise RuntimeError('相機串流確認順序錯誤')
                    metrics['ack_wait_max_ms'] = round(max(metrics['ack_wait_max_ms'],(time.monotonic()-waiting)*1000),1)
                    pending -= 1
        except Exception:
            await device.close()
            raise

    playback = asyncio.create_task(transmit())
    try:
        await asyncio.shield(playback)
    except asyncio.CancelledError:
        stop.set()
        producer.cancel()
        # Wake a transmitter awaiting cloud data, then drain submitted ACKs.
        while not queue.empty():
            queue.get_nowait()
        queue.put_nowait(None)
        await asyncio.gather(playback, return_exceptions=True)
        raise
    finally:
        producer.cancel()
        await asyncio.gather(producer, return_exceptions=True)
