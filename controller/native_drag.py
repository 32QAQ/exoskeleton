"""Native CAN process adapter; this layer never computes the follow torque."""
import json
import os
import subprocess
import threading
import time
from pathlib import Path


class NativeDrag:
    def __init__(self, interface, controls, read_only=False, executable=None):
        path=Path(executable) if executable else Path(__file__).parent/'native/drag_rt'
        if not path.is_file():
            raise RuntimeError('缺少 C++ 减阻程序，请先编译 native/drag_rt.cpp')
        self.latest=None;self.received=0.;self.errors=[];self.closed=False
        self.hz=500 if len(controls)<=4 else 250
        args=[str(path),interface,str(self.hz)]+(['--read-only'] if read_only else [])
        self.process=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
                                      text=True,encoding='utf-8',bufsize=1)
        threading.Thread(target=self._read,daemon=True).start()
        threading.Thread(target=self._errors,daemon=True).start()
        try:
            for c in controls:
                m=c['model'];limits=c['limits']
                self.send('AXIS '+' '.join(map(str,[c['id'],m['fc_positive_nm'],m['breakaway_nm'],m['output_cap_nm'],
                    m['slew_nm_s'],m['breakaway_slew_nm_s'],m['fade_start_rpm'],m['fade_stop_rpm'],
                    limits['speed_limit_rpm'],limits['feedback_limit_nm']])))
            self.send('START')
            end=time.monotonic()+1
            while self.latest is None and time.monotonic()<end and self.process.poll() is None:time.sleep(.005)
            if self.latest is None:raise RuntimeError('C++ 循环启动失败：'+''.join(self.errors))
        except BaseException:
            self.close();raise

    def _read(self):
        for line in self.process.stdout:
            try:self.latest=json.loads(line);self.received=time.monotonic()
            except ValueError:continue

    def _errors(self):
        for line in self.process.stderr:self.errors=(self.errors+[line])[-10:]

    def send(self,line):
        if self.process.poll() is not None:raise RuntimeError('C++ 循环已退出：'+''.join(self.errors))
        self.process.stdin.write(line+'\n');self.process.stdin.flush()

    def snapshot(self):
        if self.process.poll() is not None or time.monotonic()-self.received>.3:
            raise RuntimeError('C++ 循环状态中断：'+''.join(self.errors))
        result=dict(self.latest);result['snapshot_age_ms']=(time.monotonic()-self.received)*1000
        return result

    def stop(self,ident=None):
        self.send('STOPALL' if ident is None else 'STOP '+str(ident))
        end=time.monotonic()+.25
        while time.monotonic()<end:
            if self.latest and all(not a['active'] for a in self.latest['axes'] if ident is None or a['id']==ident):return
            if self.process.poll() is not None:return
            time.sleep(.003)
        raise RuntimeError('C++ 停止确认超时')

    def close(self):
        if self.closed:return
        self.closed=True
        try:
            if self.process.poll() is None:
                self.send('QUIT');self.process.wait(timeout=.5)
        except (OSError,RuntimeError,subprocess.TimeoutExpired):
            self.process.terminate()
            try:self.process.wait(timeout=.5)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait(timeout=.5)
        finally:
            for stream in (self.process.stdin,self.process.stdout,self.process.stderr):
                if stream:stream.close()
