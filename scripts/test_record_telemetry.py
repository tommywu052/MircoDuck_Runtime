"""Validate recorder wire format and identity with a local fake Unix socket."""
import asyncio
import json
import os
from pathlib import Path
import tempfile
import unittest
import record_telemetry


@unittest.skipUnless(os.name == 'posix', 'Unix socket recorder requires Linux')
class RecorderTests(unittest.IsolatedAsyncioTestCase):
    async def test_subscribe_only_and_flush_consumer_compatible_records(self):
        with tempfile.TemporaryDirectory(prefix='duck-recorder-test-') as temp:
            root = Path(temp)
            received = []
            release = asyncio.Event()
            closed = asyncio.Event()

            async def fake(reader, writer):
                try:
                    received.append(json.loads(await reader.readline()))
                    writer.write(b'{"method":"robot.state","params":{"policy":"stand"}}\n')
                    await writer.drain()
                    await release.wait()
                finally:
                    writer.close()
                    await writer.wait_closed()
                    closed.set()

            server = await asyncio.start_unix_server(fake, str(root / 'fake.sock'))
            status = {}
            task = asyncio.create_task(record_telemetry.record(str(root / 'fake.sock'), root / 'logs', status))
            try:
                for _ in range(100):
                    if status.get('recording', {}).get('ready'):
                        break
                    await asyncio.sleep(.01)
                self.assertTrue(status.get('recording', {}).get('ready'))
                recording = status['recording']
                path = Path(recording['path'])
                row = json.loads(path.read_text())
                self.assertIn('received_unix', row)
                self.assertEqual(row['state']['policy'], 'stand')
                self.assertEqual(recording['inode'], path.stat().st_ino)
                self.assertEqual(recording['device'], path.stat().st_dev)
                self.assertEqual(len(received), 1)
                self.assertEqual(received[0]['method'], 'robot.subscribe')
            finally:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
                release.set()
                await asyncio.wait_for(closed.wait(), 2)
                server.close()
                await server.wait_closed()


if __name__ == '__main__':
    unittest.main()
