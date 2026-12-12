"""Local subprocess channels for the shared Radxa adapters; no SSH or network hop."""
import os
from pathlib import Path
import select
import shlex
import signal
import subprocess
import tempfile
import threading


class LocalChannel:
    def __init__(self):
        self.process=None
        self.timeout=8
        self._closed=False
        self._stderr=None
        self._grace=.5
        self._write_lock=threading.Lock()

    @property
    def closed(self):
        return self._closed

    def settimeout(self,value):
        self.timeout=value

    def exec_command(self,command):
        if self.process is not None:raise RuntimeError('Channel already started')
        # Callers supply fixed internal commands. No shell, self-SSH or password.
        args=shlex.split(command)
        if not args or args[0]=='sudo':raise ValueError('Local commands must run directly')
        if any('board_camera_stream.py' in arg for arg in args):self._grace=7
        self._stderr=tempfile.TemporaryFile()
        self.process=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
            stderr=self._stderr,bufsize=0,start_new_session=True)

    def recv(self,size):
        if self.closed:return b''
        fd=self.process.stdout.fileno()
        if not select.select([fd],[],[],self.timeout)[0]:raise TimeoutError('Local channel read timed out')
        value=os.read(fd,size)
        if not value:self._closed=True
        return value

    def recv_ready(self):
        if self.closed:return False
        return bool(select.select([self.process.stdout.fileno()],[],[],0)[0])

    def sendall(self,data):
        with self._write_lock:
            view=memoryview(data)
            while view:
                if self.closed:raise ConnectionError('Local channel closed')
                fd=self.process.stdin.fileno()
                if not select.select([],[fd],[],self.timeout)[1]:raise TimeoutError('Local channel write timed out')
                written=os.write(fd,view)
                view=view[written:]

    def shutdown_write(self):
        if self.process and self.process.stdin and not self.process.stdin.closed:
            self.process.stdin.close()

    def exit_status_ready(self):
        return self.process is not None and self.process.poll() is not None

    def recv_exit_status(self):
        return self.process.wait(timeout=40)

    def read_stderr(self, limit=65536):
        if self._stderr is None:
            return b''
        self._stderr.seek(0)
        return self._stderr.read(limit)

    def close(self):
        self._closed=True
        if self.process:
            if self.process.poll() is None:
                try:
                    os.killpg(self.process.pid,signal.SIGTERM)
                    self.process.wait(timeout=.1)
                except ProcessLookupError:pass
                except subprocess.TimeoutExpired:
                    # The camera helper must finish stopping the ISP. Reap without
                    # blocking the async control heartbeat while it cleans up.
                    def reap():
                        try:self.process.wait(timeout=self._grace)
                        except subprocess.TimeoutExpired:
                            try:os.killpg(self.process.pid,signal.SIGKILL)
                            except ProcessLookupError:pass
                            self.process.wait(timeout=1)
                    threading.Thread(target=reap,daemon=True).start()
            for stream in (self.process.stdin,self.process.stdout):
                if stream:
                    try:stream.close()
                    except OSError:pass
        if self._stderr:self._stderr.close()


class LocalFiles:
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def listdir(self,path):return [p.name for p in Path(path).iterdir()]
    def open(self,path,mode='rb'):
        if mode not in ('r','rb'):raise ValueError('Sound bank access is read only')
        return open(path,'rb')


class LocalClient:
    def __init__(self):self.channels=[];self.active=True
    def get_transport(self):return self
    def is_active(self):return self.active
    def open_session(self,timeout=8):
        self.channels=[c for c in self.channels if not c.closed]
        channel=LocalChannel();channel.settimeout(timeout);self.channels.append(channel)
        return channel
    def open_sftp(self):return LocalFiles()
    def close(self):
        self.active=False
        for channel in self.channels:channel.close()
        self.channels.clear()
