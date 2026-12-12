"""Run loopback PC inference and a loopback-only reverse SSH forwarding lease.

No motion acquisition or robot.move calls. The board owns goals and checks each
response's freshness. Losing the PC connection leaves its existing stop path.
"""
import argparse
import json
from pathlib import Path
import select
import signal
import socket
import sys
import threading
import time

from rl_navigation import OnnxActor
from rl_policy_server import PolicySession, make_server

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'radxa_media'))
from remote import connect


def relay(channel, port):
    try:
        with socket.create_connection(('127.0.0.1', port), timeout=3) as target:
            target.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            target.settimeout(3)
            channel.settimeout(3)
            while True:
                ready, _, _ = select.select([target, channel], [], [], 5)
                for source in ready:
                    data = source.recv(65536)
                    if not data:
                        return
                    (channel if source is target else target).sendall(data)
    except (OSError, EOFError):
        pass
    finally:
        channel.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--model', type=Path, required=True)
    p.add_argument('--manifest', type=Path, required=True)
    p.add_argument('--port', type=int, default=18098)
    p.add_argument('--status', type=Path, required=True)
    p.add_argument('--diagnostic-only', action='store_true',
                   help='Restore/test connectivity while rejecting all motion sessions')
    a = p.parse_args()
    if not 1024 <= a.port <= 65535:
        raise ValueError('Invalid inference port')
    actor = OnnxActor(a.model, a.manifest)
    server = make_server(PolicySession(actor, diagnostic_only=a.diagnostic_only), a.port)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    halt = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: halt.set())
    a.status.parent.mkdir(parents=True, exist_ok=True)

    def status(connected, error=None):
        payload = dict(time=time.time(), pc_model_sha256=actor.sha256, port=a.port,
                       connected=connected, error=error, motor_commands_sent=0,
                       diagnostic_only=a.diagnostic_only)
        tmp = a.status.with_suffix('.tmp')
        tmp.write_text(json.dumps(payload, indent=2), encoding='utf-8')
        tmp.replace(a.status)
        print(json.dumps(payload), flush=True)

    client = None
    try:
        while not halt.is_set():
            try:
                client = connect()
                transport = client.get_transport()
                # Small HTTP requests also cross the outer SSH TCP socket.
                # Disabling Nagle only on the loopback socket leaves SSH packets
                # waiting for acknowledgements on the wireless connection.
                transport.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                transport.set_keepalive(5)

                def accepted(channel, *_):
                    threading.Thread(target=relay, args=(channel, a.port), daemon=True).start()

                transport.request_port_forward('127.0.0.1', a.port, accepted)
                status(True)
                while not halt.wait(1.) and transport.is_active():
                    pass
                if not halt.is_set():
                    status(False, 'SSH connection lost; board stops until fresh replies return')
            except Exception as e:
                status(False, str(e))
            finally:
                if client:
                    client.close()
                    client = None
            halt.wait(3.)
    finally:
        status(False, 'PC inference stopped')
        server.shutdown()
        server.server_close()
        worker.join(2.)


if __name__ == '__main__':
    main()
