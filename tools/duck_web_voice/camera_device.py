"""Bounded HTTP adapter for the existing DFR1154 4-second audio firmware."""
import asyncio
import ipaddress
import json
import re
import socket
from aiohttp import ClientTimeout


class CameraDevice:
    def __init__(self, http, ip, token):
        if not re.fullmatch(r'duck-head-[0-9a-f]{6}\.local', ip):
            self.validate_address(ip)
        if not token or '\n' in token or '\r' in token:
            raise ValueError('Camera token is missing or invalid')
        self.http, self.ip, self.token = http, ip, token

    @staticmethod
    def validate_address(value):
        address = ipaddress.ip_address(value)
        if (address.version != 4 or not address.is_private or address.is_loopback
                or address.is_unspecified or address.is_multicast or address.is_link_local):
            raise ValueError('Camera must have a LAN IPv4 address')
        return str(address)

    async def resolve_address(self):
        if not self.ip.endswith('.local'):
            return self.validate_address(self.ip)
        # Re-resolve on HTTP requests and WebSocket reconnects after Wi-Fi changes.
        # Connect to the checked literal address, avoiding a second DNS lookup.
        rows = await asyncio.wait_for(asyncio.get_running_loop().getaddrinfo(
            self.ip, None, family=socket.AF_INET, type=socket.SOCK_STREAM), 4)
        if not rows:
            raise RuntimeError('Camera name has no IPv4 address')
        return self.validate_address(rows[0][4][0])

    async def request(self, path, payload=None, image=False):
        port = 80 if image else 82
        method = 'GET' if payload is None else 'POST'
        address = await self.resolve_address()
        async with self.http.request(method, f'http://{address}:{port}/{path}', data=payload,
                headers={} if image else {'X-DFR-Token': self.token},
                timeout=ClientTimeout(total=8 if image else 40), allow_redirects=False) as response:
            if response.status != 200:
                raise RuntimeError('相機介面無法使用，請確認 IP、token 與供電')
            data = bytearray()
            async for chunk in response.content.iter_chunked(16384):
                data.extend(chunk)
                if len(data) > 1_500_000:
                    raise ValueError('Camera payload exceeded limit')
            return bytes(data)

    async def health(self):
        value = json.loads(await self.request('health'))
        if not (value.get('mic') and value.get('speaker') and value.get('sample_rate') == 24000
                and value.get('record_seconds') == 4):
            raise RuntimeError('相機韌體音訊設定與預期不同')
        return value

    async def record(self):
        pcm = await self.request('record', b'')
        if len(pcm) != 192000:
            raise ValueError('相機錄音長度錯誤')
        return pcm

    async def snapshot(self):
        jpeg = await self.request('capture', image=True)
        if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
            raise ValueError('相機未傳回 JPEG')
        return jpeg

    async def play(self, pcm):
        if not pcm or len(pcm) % 2 or len(pcm) > 48000*25:
            raise ValueError('Invalid speaker PCM')
        await self.request('play', pcm)

    async def cue(self, awake=True):
        from camera_sound import notification_pcm
        pcm = await asyncio.to_thread(notification_pcm, awake)
        await self.play(pcm)
