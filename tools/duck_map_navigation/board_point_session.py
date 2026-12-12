"""Pause the gamepad publisher only for one authorized trial, then restore it."""
import json,socket,subprocess,sys
from pathlib import Path

def voice_status():
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(1);s.connect('/run/radxa-voice/control.sock');s.sendall(b'{"kind":"status"}\n')
        return json.loads(s.makefile().readline())

def main():
    if '--live' not in sys.argv:raise RuntimeError('Session wrapper is for an authorized live trial only')
    v=voice_status()
    if not v.get('neutral') or v.get('action') or v.get('voice_backup',{}).get('ready'):
        raise RuntimeError('Competing manual or voice motion; trial not started')
    active=subprocess.run(['systemctl','is-active','--quiet','padd.service']).returncode==0
    try:
        if active:subprocess.run(['systemctl','stop','padd.service'],check=True,timeout=8)
        return subprocess.call([sys.executable,str(Path(__file__).with_name('board_point_bridge_native.py')),*sys.argv[1:]])
    finally:
        if active:
            subprocess.run(['systemctl','start','padd.service'],check=True,timeout=8)
            print(json.dumps({'event':'gamepad_service_restored'}),flush=True)

if __name__=='__main__':raise SystemExit(main())
