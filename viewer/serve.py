"""Local preview and GET-only RDK telemetry. No motor command forwarding."""
import argparse
import http.client
import json
import threading
import time
from pathlib import Path
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parent


class Telemetry:
    def __init__(self, ports=(18765, 18767)):
        self.ports = ports
        self.port = None
        self.connection = None
        self.visualization = None
        self.lock = threading.Lock()
        self.retry_after = 0
        self.last_error = ''

    def close(self):
        if self.connection:
            self.connection.close()
        self.connection = None
        self.visualization = None

    def get(self, path):
        if path not in ('/api/state', '/api/visualization'):
            raise ValueError('Telemetry path rejected')
        self.connection.request('GET', path, headers={'Accept': 'application/json'})
        response = self.connection.getresponse()
        data = response.read()
        if response.status != 200:
            raise RuntimeError('RDK HTTP %s' % response.status)
        return json.loads(data)

    def read(self):
        with self.lock:
            if time.monotonic() < self.retry_after:
                raise RuntimeError(self.last_error)
            errors = []
            offline = None
            ports = [self.port] + [p for p in self.ports if p != self.port] if self.port else self.ports
            for port in ports:
                try:
                    if self.port != port or not self.connection:
                        self.close()
                        self.port = port
                        self.connection = http.client.HTTPConnection('127.0.0.1', port, timeout=.8)
                    started = time.monotonic()
                    state = self.get('/api/state')
                    if state.get('app') != 'hightorque-console' or state.get('backend') != 'socketcan' or state.get('demo') is not False:
                        raise RuntimeError('入口不是 RDK SocketCAN 实机工作台')
                    if not self.visualization or self.visualization.get('revision') != state.get('visualization_revision'):
                        self.visualization = self.get('/api/visualization')
                    if self.visualization.get('config_error'):
                        raise RuntimeError('关节映射异常：' + str(self.visualization['config_error']))
                    if not state.get('visualization_revision') or self.visualization.get('revision') != state['visualization_revision']:
                        raise RuntimeError('关节零位正在更新，等待一致数据')
                    result = {'ok': True, 'source': 'http://127.0.0.1:%d' % port,
                              'state': state, 'visualization': self.visualization,
                              'request_ms': round((time.monotonic() - started) * 1000, 1)}
                    if state.get('connected') is True:
                        return result
                    offline = result
                except Exception as error:
                    errors.append('%s: %s' % (port, error))
                    self.close()
            if offline:
                return offline
            self.last_error = 'RDK 工作台不可达，请检查 SSH 隧道。' + '；'.join(errors)
            self.retry_after = time.monotonic() + 1
            raise RuntimeError(self.last_error)


class Handler(SimpleHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    telemetry = Telemetry()

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(ROOT), **kwargs)

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        super().end_headers()

    def send_json(self, data, status=200):
        raw = json.dumps(data, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        if self.headers.get('Host') not in ('127.0.0.1:%d' % self.server.server_port, 'localhost:%d' % self.server.server_port):
            return self.send_json({'ok': False, 'error': 'Host rejected'}, 403)
        path = urlsplit(self.path).path
        if path == '/api/live':
            try:
                return self.send_json(self.telemetry.read())
            except ConnectionError:
                return
            except Exception as error:
                try:
                    return self.send_json({'ok': False, 'error': str(error)}, 503)
                except ConnectionError:
                    return
        if path.startswith('/api/'):
            return self.send_json({'ok': False, 'error': '这里只提供实机姿态读取'}, 404)
        return super().do_GET()

    def do_POST(self):
        self.close_connection = True
        self.send_json({'ok': False, 'error': '只读预览不接受控制命令'}, 405)

    def log_message(self, format, *args):
        if urlsplit(self.path).path != '/api/live':
            super().log_message(format, *args)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=9076)
    args = parser.parse_args()
    print('Read-only arm preview: http://127.0.0.1:%d/' % args.port, flush=True)
    ThreadingHTTPServer(('127.0.0.1', args.port), Handler).serve_forever()
