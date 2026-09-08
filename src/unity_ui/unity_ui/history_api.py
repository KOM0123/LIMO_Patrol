"""Read-only history API for the separately developed GUI.

Loopback binding only. Remote deployment requires an authenticated reverse
proxy; this module neither exposes robot commands nor replays saved commands.
"""

from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from urllib.parse import parse_qs, urlparse

from unity_ui.history_loader import HistoryLoader


def make_server(root, port):
    """Construct but do not start the loopback HTTP server."""
    loader = HistoryLoader(root)

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(2.)

        def log_message(self, *args):
            pass

        def do_GET(self):
            parsed = urlparse(self.path)
            try:
                if parsed.path == '/api/history':
                    view = loader.refresh()
                    payload = json.dumps(dict(
                        loaded=view.loaded, complete=view.complete,
                        issues=view.issues, latest=view.latest,
                        history=view.history), allow_nan=False,
                        ensure_ascii=False).encode('utf-8')
                    content_type = 'application/json; charset=utf-8'
                elif parsed.path == '/api/image':
                    params = parse_qs(parsed.query)
                    paths = params.get('path', [])
                    if len(paths) != 1:
                        raise ValueError('one image path required')
                    # Only expose images referenced by committed event history.
                    view = loader.refresh()
                    allowed = {row['payload']['event'][key]
                               for records in view.history.values()
                               for row in records
                               for key in ('original_image_path',
                                           'annotated_image_path')}
                    if paths[0] not in allowed:
                        self.send_error(404)
                        return
                    payload = loader.image_bytes(
                        paths[0], max_bytes=16 * 1024 ** 2)
                    content_type = 'image/jpeg'
                else:
                    self.send_error(404)
                    return
                if len(payload) > 32 * 1024 ** 2:
                    self.send_error(413, 'history requires paginated export')
                    return
                self.send_response(200)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(payload)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.end_headers()
                self.wfile.write(payload)
            except (OSError, ValueError, KeyError):
                self.send_error(503, 'History or evidence unavailable')

    server = HTTPServer(('127.0.0.1', port), Handler)
    return server
