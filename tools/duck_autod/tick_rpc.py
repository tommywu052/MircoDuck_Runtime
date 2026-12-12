"""One ordered, acknowledged robotd frame on a persistent local connection.

No retries: a partial frame is followed by the supervisor's normal stop cleanup.
"""
import json,socket,time

class TickRPC:
    def __init__(self,path,timeout=.1):
        self.timeout=timeout;self.seq=0
        self.socket=socket.socket(socket.AF_UNIX);self.socket.settimeout(timeout)
        try:self.socket.connect(path);self.reader=self.socket.makefile('rb')
        except Exception:self.socket.close();raise

    def send(self,items):
        start=time.monotonic();ids=[];lines=[]
        for method,params in items:
            self.seq+=1;ids.append(self.seq)
            lines.append(json.dumps(dict(jsonrpc='2.0',id=self.seq,method=method,params=params))+'\n')
        self.socket.sendall(''.join(lines).encode())
        for ident in ids:
            remaining=self.timeout-(time.monotonic()-start)
            if remaining<=0:raise TimeoutError('robot_frame_ack_timeout')
            self.socket.settimeout(remaining)
            line=self.reader.readline(65536)
            if not line:raise EOFError('robot_frame_disconnected')
            reply=json.loads(line)
            if reply.get('id')!=ident:raise RuntimeError('robot_frame_ack_mismatch')
            if reply.get('error') or reply.get('result',{}).get('accepted') is False:
                raise RuntimeError('robot_frame_rejected:'+str(reply))
        self.socket.settimeout(self.timeout)

    def close(self):
        self.reader.close();self.socket.close()
