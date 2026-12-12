"""Forward the PC control page to the board; audio processing stays on Radxa."""
import argparse
import select
import socket
import socketserver
import threading

from paramiko import SSHException
from remote import connect


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--local-port', type=int, default=19541)
    parser.add_argument('--vision-port', type=int, help='Optional dedicated PC image processor port')
    parser.add_argument('--board-vision-port', type=int, default=19545)
    args = parser.parse_args()
    if not 1024 <= args.local_port <= 65535:
        parser.error('--local-port must be between 1024 and 65535')
    for port in (args.vision_port, args.board_vision_port):
        if port is not None and not 1024 <= port <= 65535:
            parser.error('vision ports must be between 1024 and 65535')
    client = connect()
    lock = threading.Lock()
    client.get_transport().set_keepalive(20)

    def reverse(channel, origin, destination):
        def forward():
            try:
                with socket.create_connection(('127.0.0.1', args.vision_port), timeout=5) as target:
                    while True:
                        ready, _, _ = select.select([target, channel], [], [], 30)
                        for source in ready:
                            data = source.recv(65536)
                            if not data:
                                return
                            (channel if source is target else target).sendall(data)
            except (OSError, EOFError, SSHException):
                pass
            finally:
                channel.close()
        threading.Thread(target=forward, daemon=True).start()

    def configure_transport():
        client.get_transport().set_keepalive(20)
        if args.vision_port:
            client.get_transport().request_port_forward('127.0.0.1', args.board_vision_port, reverse)

    configure_transport()

    def connection():
        nonlocal client
        with lock:
            if not client.get_transport() or not client.get_transport().is_active():
                client.close()
                client = connect()
                configure_transport()
            return client.get_transport()

    class Handler(socketserver.BaseRequestHandler):
        def handle(self):
            channel = None
            try:
                transport = connection()
                channel = transport.open_channel('direct-tcpip', ('127.0.0.1', 19543),
                                                 self.client_address)
                while True:
                    ready, _, _ = select.select([self.request, channel], [], [], 30)
                    if not transport.is_active():
                        break
                    for source in ready:
                        data = source.recv(65536)
                        if not data:
                            return
                        (channel if source is self.request else self.request).sendall(data)
            except (OSError, EOFError, SSHException):
                pass
            finally:
                if channel:
                    channel.close()

    class Server(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    halt = threading.Event()
    def maintain():
        while not halt.wait(5):
            try:
                connection()
            except (OSError, EOFError, SSHException):
                pass
    if args.vision_port:
        threading.Thread(target=maintain, daemon=True).start()
    try:
        with Server(('127.0.0.1', args.local_port), Handler) as server:
            server.serve_forever()
    finally:
        halt.set()
        client.close()


if __name__ == '__main__':
    main()
