"""Persistent authenticated PCM WebSocket; one reader, bounded queues and ACKs."""
import asyncio
from aiohttp import WSMsgType
from camera_device import CameraDevice


class StreamingDevice(CameraDevice):
    streaming = True
    frame_bytes = 3840  # 80 ms PCM16LE, mono 24 kHz
    playback_window = 4  # Keep I2S fed while earlier write ACKs are in transit.

    def __init__(self,*args):
        super().__init__(*args)
        self.ws=None
        self.reader=None
        self.mic=asyncio.Queue(maxsize=16)
        self.ack=asyncio.Queue(maxsize=8)
        self.listening=False
        self.lock=asyncio.Lock()

    @staticmethod
    def clear(queue):
        while not queue.empty(): queue.get_nowait()

    async def connect(self):
        if self.ws and not self.ws.closed and self.reader and not self.reader.done(): return
        await self.close()
        address=await self.resolve_address()
        self.ws=await self.http.ws_connect(f'http://{address}:82/audio',
            headers={'X-DFR-Token':self.token},heartbeat=10,max_msg_size=8192,
            timeout=5,autoclose=True)
        self.reader=asyncio.create_task(self.receive())

    async def receive(self):
        try:
            async for message in self.ws:
                if message.type==WSMsgType.BINARY:
                    if len(message.data)!=self.frame_bytes:
                        raise RuntimeError('相機串流格式錯誤')
                    if self.listening:
                        if self.mic.full(): raise RuntimeError('相機串流處理落後，已丟棄過時音訊')
                        self.mic.put_nowait(message.data)
                elif message.type==WSMsgType.TEXT:
                    self.ack.put_nowait(message.json()['type'])
                elif message.type==WSMsgType.ERROR:
                    raise RuntimeError('相機 WebSocket 中斷')
            raise RuntimeError('相機 WebSocket 已關閉')
        finally:
            self.listening=False

    async def wait_queue(self,queue,timeout):
        task=asyncio.create_task(queue.get())
        try:
            done,_=await asyncio.wait((task,self.reader),timeout=timeout,return_when=asyncio.FIRST_COMPLETED)
            if self.reader in done:
                await self.reader
            if task not in done: raise RuntimeError('相機串流回應逾時')
            return task.result()
        finally:
            if not task.done(): task.cancel()
            await asyncio.gather(task,return_exceptions=True)

    async def exchange(self,send,expected):
        # A cancellation must drain the ACK for the command already on the
        # wire. Otherwise a following pause can consume an old listen ACK.
        async def operation():
            try:
                await send
                if await self.wait_queue(self.ack,4)!=expected:
                    raise RuntimeError('相機串流確認順序錯誤')
            except Exception:
                await self.close()
                raise
        task=asyncio.create_task(operation())
        try:
            await asyncio.shield(task)
        except asyncio.CancelledError:
            await asyncio.gather(task,return_exceptions=True)
            raise

    async def command(self,value,expected):
        await self.exchange(self.ws.send_str(value),expected)

    async def listen(self):
        async with self.lock:
            await self.connect()
            if self.listening:return
            self.clear(self.mic)
            self.listening=True
            await self.command('listen','listening')

    async def pause(self):
        async with self.lock:
            if not self.ws or self.ws.closed:return
            if self.listening:
                self.listening=False
                await self.command('pause','paused')
            self.clear(self.mic)

    async def frame(self):
        await self.listen()
        return await self.wait_queue(self.mic,4)

    async def record(self):
        # Four seconds is used only for noise calibration, never for turns.
        parts=[await self.frame() for _ in range(50)]
        await self.pause()
        return b''.join(parts)

    async def play(self,pcm):
        if not pcm or len(pcm)%2: raise ValueError('Invalid PCM')
        await self.connect()
        await self.pause()
        async with self.lock:
            # A write ACK means queued in I2S, whose DMA reserve is only 60 ms.
            # Waiting for that ACK before sending each 80 ms frame lets WiFi /
            # TCP round trips empty the reserve. Queue following frames
            # first, replenishing the window on each ACK. This stays bounded
            # at 320 ms and preserves ordering and cancellation guarantees.
            stop=asyncio.Event()
            async def operation():
                pending=0
                pos=0
                try:
                    while pending or (pos<len(pcm) and not stop.is_set()):
                        while pending<self.playback_window and pos<len(pcm) and not stop.is_set():
                            await self.ws.send_bytes(pcm[pos:pos+self.frame_bytes])
                            pos+=self.frame_bytes
                            pending+=1
                        if pending:
                            if await self.wait_queue(self.ack,4)!='played':
                                raise RuntimeError('相機串流確認順序錯誤')
                            pending-=1
                except Exception:
                    await self.close()
                    raise
            task=asyncio.create_task(operation())
            try:
                await asyncio.shield(task)
            except asyncio.CancelledError:
                # Stop unsent frames, but drain every submitted frame's ACK
                # before allowing a following listen / pause command.
                stop.set()
                await asyncio.gather(task,return_exceptions=True)
                raise

    async def play_stream(self, source, on_submit, current):
        from audio_stream import play_frames
        await self.connect()
        await self.pause()
        async with self.lock:
            await play_frames(self, source, on_submit, current)

    async def close(self):
        self.listening=False
        if self.ws: await self.ws.close()
        if self.reader:
            if not self.reader.done():self.reader.cancel()
            await asyncio.gather(self.reader,return_exceptions=True)
        self.ws=self.reader=None
        self.clear(self.mic);self.clear(self.ack)
