import threading
from types import SimpleNamespace
import server


def test_poll_duration_is_not_added_twice_to_encoder_age(monkeypatch):
    console = server.Console.__new__(server.Console)
    now = [100.0]
    monkeypatch.setattr(server.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(server.time, 'sleep', lambda _: None)
    console.running = True
    console.lock = threading.RLock()
    console.remote, console.demo = True, None
    console.last_browser, console.last_poll = 100.0, 99.9
    console.state = {'connected': True}
    console.defaults = {}
    console.visualization = SimpleNamespace(revision='r1')
    console.arm = SimpleNamespace(snapshot=lambda state: {'joints': []})
    def poll(request):
        now[0] += .120
        console.running = False
        return {'nodes': [{'port': 0, 'id': 1, 'age_ms': 110}]}
    console.rpc = poll
    console.accept_snapshot = console.state.update
    console.worker()
    assert console.last_poll == now[0]
    now[0] += .020
    age = console.snapshot()['nodes'][0]['age_ms']
    assert 129 <= age <= 130  # 110 ms reported age + 20 ms since receipt.
