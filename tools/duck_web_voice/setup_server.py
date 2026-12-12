"""Public, read-only certificate setup page. Never proxies robot/cloud endpoints."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


PUBLIC = Path(__file__).parent / 'public'
FILES = {'/': ('index.html', 'text/html; charset=utf-8'),
         '/duck-root-ca.crt': ('duck-root-ca.crt', 'application/x-x509-ca-cert'),
         '/duck-root-ca.cer': ('duck-root-ca.cer', 'application/pkix-cert')}


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        target = FILES.get(self.path)
        if not target:
            self.send_error(404); return
        name, mime = target
        data = (PUBLIC / name).read_bytes()
        self.send_response(200)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Cache-Control', 'no-store')
        if name.endswith(('.crt', '.cer')):
            self.send_header('Content-Disposition', f'attachment; filename="{name}"')
        self.end_headers(); self.wfile.write(data)

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--bind', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=19529)
    args = parser.parse_args()
    ThreadingHTTPServer((args.bind, args.port), Handler).serve_forever()
