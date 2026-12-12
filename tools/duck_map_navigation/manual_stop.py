"""Read-only Linux gamepad stop input, independent of padd and network."""
import os
from pathlib import Path
import select
import struct
import threading
import time

EVENT=struct.Struct('@llHHi')
def pressed_stop(kind,code,value):
    # Linux BTN_GAMEPAD range: face, shoulder, menu and stick buttons.
    return kind==1 and 0x130<=code<=0x13e and value==1

class ManualStop:
    def __init__(self,callback,required=True,on_status=None):
        self.callback=callback;self.halt=threading.Event();self.fd=None;self.thread=None
        self.required=required;self.on_status=on_status;self.status=None
    def report(self,state,device=None):
        value=dict(state=state,device=device)
        if value!=self.status:
            self.status=value
            if self.on_status:self.on_status(dict(value,at_unix=time.time()))
    def open(self):
        candidates=[]
        for p in Path('/sys/class/input').glob('event*/device/name'):
            try:
                if p.read_text().strip()=='Xbox Wireless Controller':
                    candidates.append('/dev/input/'+p.parents[1].name)
            except FileNotFoundError:continue  # Hot unplug during enumeration.
        if len(candidates)!=1:
            self.report('disconnected' if not candidates else 'ambiguous')
            raise RuntimeError('找不到唯一的 Xbox 實體停止輸入')
        self.fd=os.open(candidates[0],os.O_RDONLY|os.O_NONBLOCK)
        self.report('connected',candidates[0])
        return candidates[0]
    def start(self):
        if self.fd is None and self.required:raise RuntimeError('手柄停止輸入未開啟')
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def run(self):
        while not self.halt.is_set():
            try:
                if self.fd is None:
                    self.open()
                if not select.select([self.fd],[],[],.05)[0]:continue
                data=os.read(self.fd,EVENT.size*64)
                if not data or len(data)%EVENT.size:raise OSError('gamepad input disconnected')
                for _,_,kind,code,value in EVENT.iter_unpack(data):
                    if pressed_stop(kind,code,value):
                        self.callback('gamepad_stop');return
                    if kind==0 and code==3:raise OSError('gamepad input overflow')
            except (OSError,ValueError,RuntimeError):
                self.drop_fd()
                if self.halt.is_set():return
                if self.required:self.callback('gamepad_input_lost');return
                if not self.status or self.status['state']=='connected':self.report('unavailable')
                # Optional stop input: absence/EOF/overflow do not own the goal.
                # Reopen the current event node after hotplug or input overflow.
                self.halt.wait(.5)
    def drop_fd(self):
        if self.fd is not None:
            try:os.close(self.fd)
            except OSError:pass
            self.fd=None
    def close(self):
        self.halt.set()
        if self.thread:self.thread.join(1)
        self.drop_fd()
