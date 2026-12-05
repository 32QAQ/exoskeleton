"""A separate local process owns CAN and enforces motion leases on the RDK."""
import json
import queue
import subprocess
import sys
import threading
from pathlib import Path


class Local:
    def __init__(self):
        self.lines = queue.Queue()
        self.errors = []
        self.process = subprocess.Popen([sys.executable, '-u', str(Path(__file__).with_name('agent.py'))],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        text=True, encoding='utf-8', bufsize=1)
        threading.Thread(target=self.read_stdout, daemon=True).start()
        threading.Thread(target=self.read_stderr, daemon=True).start()
        try:
            self.info = self.rpc({'op': 'hello'})
        except BaseException:
            self.close()
            raise

    def read_stdout(self):
        for line in self.process.stdout:
            self.lines.put(line)
        self.lines.put(None)

    def read_stderr(self):
        for line in self.process.stderr:
            self.errors = (self.errors + [line])[-20:]

    def rpc(self, request):
        if self.process.poll() is not None:
            raise ConnectionError('RDK 代理已退出：' + ''.join(self.errors)[-1000:])
        self.process.stdin.write(json.dumps(request) + '\n')
        self.process.stdin.flush()
        try:
            line = self.lines.get(timeout=40 if request.get('op') in ('recover_can', 'calibrate_zero') else 8)
        except queue.Empty:
            self.process.terminate()
            raise TimeoutError('RDK 代理响应超时，已终止本次连接')
        if line is None:
            raise ConnectionError('RDK 代理已退出：' + ''.join(self.errors)[-1000:])
        response = json.loads(line)
        if not response.get('ok'):
            raise RuntimeError(response.get('error', 'RDK 操作失败'))
        return response['result']

    def close(self):
        try:
            if self.process.poll() is None:
                self.rpc({'op': 'close'})
                self.process.wait(timeout=3)
        except Exception:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        finally:
            for stream in (self.process.stdin, self.process.stdout, self.process.stderr):
                if stream:
                    stream.close()
