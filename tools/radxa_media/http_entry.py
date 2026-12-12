"""Send the Duck's plain HTTP address to its existing web console."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit


class EntryHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        # Use the address actually reached, not an untrusted Host header.
        address = self.connection.getsockname()[0]
        requested = urlsplit(self.path)
        path = requested.path if requested.path.startswith('/') else '/'
        query = '?' + requested.query if requested.query else ''
        self.send_response(302)
        self.send_header('Location', f'http://{address}:8090{path}{query}')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', '0')
        self.end_headers()

    do_HEAD = do_GET


if __name__ == '__main__':
    ThreadingHTTPServer(('0.0.0.0', 80), EntryHandler).serve_forever()
