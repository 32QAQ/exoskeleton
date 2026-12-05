import json
from http.client import HTTPConnection
import threading
import urllib.error
import urllib.request
import pytest
import server as app


def test_ssh_forward_host_and_request_token(monkeypatch):
    console=app.Console()
    monkeypatch.setattr(app,'CONSOLE',console)
    http=app.ThreadingHTTPServer(('127.0.0.1',0),app.Handler)
    thread=threading.Thread(target=http.serve_forever,daemon=True);thread.start()
    base='http://127.0.0.1:%d'%http.server_port
    try:
        req=urllib.request.Request(base+'/api/state',headers={'Host':'127.0.0.1:18767'})
        with urllib.request.urlopen(req) as response:
            state=json.load(response)
        assert state['connected'] is False and not state['allow_control']
        persistent=HTTPConnection('127.0.0.1',http.server_port,timeout=2)
        try:
            persistent.request('GET','/api/state')
            first=persistent.getresponse();assert first.version==11;first.read()
            channel=persistent.sock
            persistent.request('GET','/api/visualization')
            persistent.getresponse().read()
            assert persistent.sock is channel and channel is not None
            persistent.request('POST','/api/action',body=b'{"op":"connect"}')
            rejected=persistent.getresponse();assert rejected.status==403
            assert rejected.getheader('Connection')=='close';rejected.read()
        finally: persistent.close()
        with urllib.request.urlopen(base+'/api/joints') as response:
            arm=json.load(response)
        assert arm['side'] == 'left' and len(arm['joints']) == 4
        assert not arm['actuation_enabled'] and not arm['raw_ready']
        req=urllib.request.Request(base+'/api/joints',headers={'Host':'evil.example'})
        with pytest.raises(urllib.error.HTTPError) as error: urllib.request.urlopen(req)
        assert error.value.code == 403
        for headers in ({'Host':'evil.example'}, {'Host':'127.0.0.1:18767'},
                        {'Host':'127.0.0.1:18767','X-Console-Token':app.TOKEN,'Origin':'http://evil.example'}):
            req=urllib.request.Request(base+'/api/action',data=b'{"op":"connect","demo":true}',headers=headers)
            with pytest.raises(urllib.error.HTTPError) as error: urllib.request.urlopen(req)
            assert error.value.code == 403
        req=urllib.request.Request(base+'/api/action',data=b'{"op":"connect","demo":true}',
            headers={'Host':'127.0.0.1:18767','Origin':'http://127.0.0.1:18767','X-Console-Token':app.TOKEN})
        with urllib.request.urlopen(req) as response: assert json.load(response)['ok']
        assert console.snapshot()['demo']
        console.disconnect()
        state=console.snapshot()
        assert not state['demo'] and not state['allow_control'] and state['ports'] == [0]
        assert state['nodes'] == [] and state['motion']['recent_runs'] == []
    finally:
        console.running=False; console.disconnect(); http.shutdown(); http.server_close(); thread.join()
