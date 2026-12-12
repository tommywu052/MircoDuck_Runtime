"""systemd post-stop recovery, including an ungraceful service termination."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent/'duck_map_navigation'))
from board_point_bridge import rpc


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--runs', type=Path, default=Path('/var/lib/duck-autod'))
    a = p.parse_args()
    marker = a.runs/'control-owner.json'
    # New manual-priority sessions hold a socket lease, not this legacy marker.
    # The proxy performs ordered cleanup. A service restart must not stop a
    # hand-operated robot or reset the operator's head/body targets.
    if not marker.exists():return
    # The conflicting navigation service has already stopped before ExecStartPre.
    # Always confirm stop, even if acquisition died before writing its marker.
    rpc('/run/robotd.sock', 'robot.stop', timeout=2.)
    # Also clear persistent personality targets after an ungraceful termination.
    errors=[]
    for method,params in [('robot.head',dict(neck_pitch=0.,head_pitch=0.,head_yaw=0.,head_roll=0.)),
                          ('robot.pose',dict(z=0.,pitch=0.,roll=0.,active=False)),
                          ('robot.mouth',dict(open=0.)),('robot.sound',dict(tag='wheee',hold=False))]:
        try:
            reply=rpc('/run/robotd.sock',method,params,timeout=2.)
            if reply and reply.get('error'):raise RuntimeError(str(reply['error']))
        except Exception as e:errors.append(method+':'+str(e))
    if errors:raise RuntimeError('; '.join(errors))
    if marker.exists():
        value = json.loads(marker.read_text())
        if value.get('restore_padd'):
            subprocess.run(['systemctl','start','padd.service'], check=True, timeout=10)
        marker.unlink()


if __name__ == '__main__':
    main()
