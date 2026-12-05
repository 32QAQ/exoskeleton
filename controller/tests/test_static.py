import re
import threading
import urllib.request
from http.server import ThreadingHTTPServer
from server import Handler


def test_every_script_in_page_is_served_with_script_content_type():
    server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
    thread=threading.Thread(target=server.serve_forever,daemon=True)
    thread.start()
    base='http://127.0.0.1:%d'%server.server_port
    try:
        with urllib.request.urlopen(base) as response: html=response.read().decode()
        paths=re.findall(r'<script src="([^"]+)"',html)
        assert '/impedance.js' in paths
        for path in paths:
            with urllib.request.urlopen(base+path) as response:
                assert response.status==200
                assert 'javascript' in response.headers['Content-Type']
                assert len(response.read())>100
    finally:
        server.shutdown()
        server.server_close()
        thread.join()
