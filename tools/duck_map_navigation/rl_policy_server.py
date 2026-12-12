"""PC inference only. Bind loopback and expose through an SSH reverse tunnel.

The board supplies one-clock timestamps; this process never compares them to
the PC clock. The board checks request round-trip time before sending motion.
"""
import argparse
import json
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time

from rl_navigation import NavigationController, OnnxActor, Settings


class PolicySession:
    def __init__(self, actor, diagnostic_only=False):
        self.actor = actor
        self.diagnostic_only = diagnostic_only
        self.controller = None
        self.run = None
        self.sequence = -1
        self.last_step = 0.
        self.lock = threading.Lock()

    def handle(self, message):
        with self.lock:
            op = message['op']
            if op == 'status':
                return dict(ready=not self.diagnostic_only,
                            reason=('推論連線正常；原步態配套 RL 正在模擬驗證，尚未啟用移動' if self.diagnostic_only else ''),
                            model_sha256=self.actor.sha256,
                            manifest=self.actor.manifest, run=self.run)
            if self.diagnostic_only:
                raise ValueError('Diagnostic inference service cannot start or command a route')
            if op == 'start':
                if self.run is not None and time.monotonic()-self.last_step < 2.:
                    raise ValueError('Inference session already owned')
                settings = Settings(**self.actor.manifest.get('goal_controller', {}))
                self.controller = NavigationController(self.actor, settings)
                self.controller.start(message['goal'])
                self.run = message['run']
                self.sequence = -1
                self.last_step = time.monotonic()
                return dict(run=self.run)
            if message.get('run') != self.run or self.controller is None:
                raise ValueError('Inference session lost; explicitly start a new route')
            if op == 'stop':
                self.controller.stop()
                self.run = None
                return dict(stopped=True)
            if op != 'step' or type(message.get('sequence')) is not int or message['sequence'] <= self.sequence:
                raise ValueError('Invalid or replayed policy request')
            interrupted = message.get('interrupted', False)
            if type(interrupted) is not bool:
                raise ValueError('Interrupted flag must be boolean')
            self.sequence = message['sequence']
            if interrupted:
                self.controller.suspend()
            self.controller.applied(message['applied'])
            self.last_step = time.monotonic()
            result = self.controller.step(**message['input'])
            return dict(run=self.run, sequence=self.sequence, **result)


def make_server(session, port=8098):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def setup(self):
            super().setup()
            # Headers and the small JSON body are separate writes. Avoid
            # Nagle/delayed-ACK stalls on the persistent inference connection.
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

        def handle(self):
            try:
                super().handle()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def do_POST(self):
            try:
                size = int(self.headers.get('Content-Length', 0))
                if not 0 < size <= 32768:
                    raise ValueError('Invalid request size')
                result = session.handle(json.loads(self.rfile.read(size)))
                code = 200
            except (ValueError, KeyError, TypeError, RuntimeError) as e:
                result, code = dict(error=str(e)), 409
            payload = json.dumps(result, allow_nan=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(payload)))
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                # The board may already have discarded this expired response.
                pass

        def log_message(self, *_):
            pass
    return ThreadingHTTPServer(('127.0.0.1', port), Handler)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--model', required=True)
    p.add_argument('--manifest', required=True)
    p.add_argument('--port', type=int, default=8098)
    args = p.parse_args()
    actor = OnnxActor(args.model, args.manifest)
    server = make_server(PolicySession(actor), args.port)
    print(json.dumps(dict(event='ready', model_sha256=actor.sha256, port=args.port)), flush=True)
    try:
        server.serve_forever(.1)
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
