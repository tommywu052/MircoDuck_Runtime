"""Read complete JPEGs from the board preview, including short-lived HTTP streams."""
import asyncio

import aiohttp


async def read_frame(parts, response):
    try:
        part = await parts.next()
        if part is None:
            raise EOFError('相機已結束這段串流')
        headers = part.headers
        size = int(headers.get('Content-Length', 0))
        if headers.get('Content-Type') != 'image/jpeg' or not 32 <= size <= 4_000_000:
            raise ValueError('相機回傳的 JPEG 格式或長度無效')
        data = bytes(await part.read())
    except ValueError as exc:
        if response.content.at_eof() and str(exc).startswith(
                ("Invalid boundary b'', expected ", 'Could not find starting boundary ')):
            raise EOFError('相機在下一張影格前結束串流') from exc
        raise
    except AssertionError as exc:
        if response.content.at_eof() and 'reader did not read all the data' in str(exc):
            raise EOFError('接收 JPEG 途中斷流') from exc
        raise
    if len(data) != size or not data.startswith(b'\xff\xd8') or not data.endswith(b'\xff\xd9'):
        raise ValueError('相機送出的 JPEG 不完整')
    return data, headers


async def camera_frames(duck, on_disconnect=None):
    timeout = aiohttp.ClientTimeout(total=None, sock_connect=4, sock_read=8)
    for attempt in range(3):
        try:
            async with duck.http.get(duck.base + '/camera.mjpg', timeout=timeout, allow_redirects=False) as response:
                response.raise_for_status()
                parts = aiohttp.MultipartReader.from_response(response)
                while True:
                    yield await read_frame(parts, response)
        except (EOFError, aiohttp.ClientConnectionError, aiohttp.ClientPayloadError, TimeoutError,
                aiohttp.ClientResponseError) as exc:
            if isinstance(exc, aiohttp.ClientResponseError) and exc.status not in (502, 503, 504):
                raise
            if on_disconnect:
                on_disconnect()
            if attempt == 2:
                raise ConnectionError('相機串流中斷，重新連線兩次後仍無法持續取像') from exc
            await asyncio.sleep(.15 * (attempt + 1))
