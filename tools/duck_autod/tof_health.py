"""Read sensor health separately from obstacle geometry; offline spoken alerts."""
import json
from pathlib import Path
import socket
import subprocess
import threading
import time


def describe(value):
    r=value.get('recovery') or {}
    state=r.get('state','disconnected')
    attempt=r.get('attempt',0);limit=r.get('max_retries',3)
    if state=='failed':message='ToF 測距異常，已重試 3 次仍失敗。請停止展示，將小鴨關機再開機。'
    elif state=='retrying' or state=='initializing' and attempt:
        message=f'ToF 測距異常，正在重新初始化（第 {attempt}/{limit} 次）。暫停移動。'
    elif state=='initializing':message='正在初始化 ToF，請稍候；尚未開始移動。'
    elif state=='standby':message='ToF 待機；開始展示後會確認測距。'
    elif state=='verifying':message='正在確認 ToF 測距資料，請稍候。'
    elif state=='ready' and r.get('ready'):message='ToF 測距正常'
    elif state=='ready':message='ToF 測距資料中斷，暫停移動並等待恢復。'
    else:message='無法連線 ToF 服務，暫停移動；若持續無法恢復，請將小鴨關機再開機。'
    return dict(r,state=state,ready=bool(r.get('ready')),message=message,
                severity='error' if state in ('failed','disconnected') else 'ok' if r.get('ready') else 'warning')


class WarningSpeaker:
    """Play local speech without the network or robot motor commands."""
    def __init__(self):
        self.lock=threading.Lock();self.serial=0;self.proc=None

    def announce(self,kind):
        path=Path(__file__).with_name('alerts')/(kind+'.wav')
        if not path.is_file():return
        with self.lock:
            self.serial+=1;serial=self.serial
        def play():
            # A duck vocalisation may still own ALSA; bounded retry, no global reset.
            for _ in range(5):
                with self.lock:
                    if serial!=self.serial:return
                    if self.proc and self.proc.poll() is None:self.proc.terminate()
                    try:
                        proc=subprocess.Popen(['aplay','-q','-D','plughw:aic3104',str(path)],
                            stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
                    except OSError:return
                    self.proc=proc
                try:result=proc.wait(timeout=12)
                except subprocess.TimeoutExpired:proc.kill();proc.wait();return
                if result==0:return
                time.sleep(.5)
        threading.Thread(target=play,daemon=True).start()

    def close(self):
        with self.lock:
            self.serial+=1
            if self.proc and self.proc.poll() is None:self.proc.terminate()


class ToFHealth:
    def __init__(self,path='/run/tofd/tof.sock'):
        self.path=path;self.lock=threading.Lock();self.halt=threading.Event()
        self.value={};self.at=0.;self.speaker=WarningSpeaker()
        self.thread=threading.Thread(target=self.poll,daemon=True);self.thread.start()

    def poll(self):
        while not self.halt.is_set():
            try:
                with socket.socket(socket.AF_UNIX) as s:
                    s.settimeout(.3);s.connect(self.path)
                    s.sendall(b'{"jsonrpc":"2.0","id":1,"method":"tof.status"}\n')
                    with s.makefile('rb') as f:value=json.loads(f.readline(65536))['result']
            except (OSError,ValueError,KeyError):value={}
            with self.lock:self.value=value;self.at=time.monotonic()
            self.halt.wait(.25)

    def snapshot(self):
        with self.lock:
            value=self.value if time.monotonic()-self.at<=1. else {}
            return describe(value)

    def close(self):
        self.halt.set();self.thread.join(1.);self.speaker.close()
