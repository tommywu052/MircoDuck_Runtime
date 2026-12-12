"""Subscribe to robot.state for Flamingo recording. Never issue motor commands."""
import argparse
import asyncio
import json
import os
from pathlib import Path
import time
from aiohttp import web


async def record(socket, directory, status):
    directory.mkdir(parents=True, exist_ok=True)
    while True:
        try:
            reader, writer = await asyncio.open_unix_connection(socket)
            try:
                writer.write(b'{"jsonrpc":"2.0","id":1,"method":"robot.subscribe","params":{}}\n')
                await writer.drain()
                name = directory / (time.strftime('%Y%m%d-%H%M%S') + f'-{time.time_ns()}.jsonl')
                with name.open('x', encoding='utf-8') as output:
                    info = os.fstat(output.fileno())
                    status['recording'] = dict(path=str(name.resolve()), inode=info.st_ino,
                        device=info.st_dev, boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                        ready=False, error=None)
                    while line := await asyncio.wait_for(reader.readline(), timeout=5):
                        message = json.loads(line)
                        if message.get('method') == 'robot.state':
                            stamp = time.time()
                            output.write(json.dumps({'received_unix': stamp, 'state': message['params']}) + '\n')
                            output.flush()
                            status.update(last_received=stamp, error=None)
                            status['recording']['ready'] = True
            finally:
                writer.close()
                await writer.wait_closed()
        except (OSError, TimeoutError, ValueError, KeyError) as error:
            status['error'] = type(error).__name__
            if status.get('recording'):
                status['recording']['ready'] = False
            print(f'Telemetry reconnect: {type(error).__name__}', flush=True)
        await asyncio.sleep(1)


async def serve(socket, directory, port):
    status = {'last_received': 0., 'recording': None, 'error': 'connecting'}

    async def state(request):
        age = time.time() - status['last_received']
        return web.json_response(dict(age_s=age, error=status['error'], recording=status['recording'],
                                      runtime_ready=age < .5 and status['error'] is None, dropped_logs=0))

    app = web.Application()
    app.router.add_get('/api/state', state)
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    task = None
    try:
        await web.TCPSite(runner, '127.0.0.1', port).start()
        task = asyncio.create_task(record(socket, directory, status))
        await task
    finally:
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        await runner.cleanup()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--socket', default=os.environ.get('DUCK_ROBOT_SOCKET', '/run/robotd.sock'))
    parser.add_argument('--directory', type=Path,
                        default=Path(os.environ.get('DUCK_TELEMETRY_DIR', '/var/lib/microduck-runtime/telemetry')))
    parser.add_argument('--port', type=int, default=8098)
    args = parser.parse_args()
    try:
        asyncio.run(serve(args.socket, args.directory, args.port))
    except KeyboardInterrupt:
        pass
