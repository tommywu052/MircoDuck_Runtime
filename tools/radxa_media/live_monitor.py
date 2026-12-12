"""PC-only status logger; never starts hardware or changes control settings."""
import datetime
import json
from pathlib import Path
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[2]/'output/radxa_media'


def main():
    ROOT.mkdir(parents=True, exist_ok=True)
    disconnected_at = None
    session = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    stop = ROOT/'live-monitor.stop'
    stop.unlink(missing_ok=True)
    with (ROOT/f'live-monitor-{session}.jsonl').open('a', encoding='utf-8') as log:
        while not stop.exists():
            row = {'utc': datetime.datetime.now(datetime.timezone.utc).isoformat(), 'session': session}
            try:
                with urllib.request.urlopen('http://127.0.0.1:19541/voice/camera/status', timeout=3) as response:
                    state = json.load(response)
                with urllib.request.urlopen('http://127.0.0.1:19541/camera/status', timeout=3) as response:
                    camera = json.load(response)
                motion = state.get('radxa_motion', {})
                row.update(connected=bool(motion.get('connected')), soc_c=motion.get('board_temp_c'),
                    mode=state.get('mode'), phase=state.get('phase'), policy=motion.get('policy'),
                    gate=motion.get('gate'), motion_revision=motion.get('motion_revision'),
                    action=motion.get('action'), last_result=motion.get('last_result'),
                    camera_running=camera.get('running'), camera_frames=camera.get('frames'))
            except Exception as exc:
                row.update(connected=False, error=type(exc).__name__)
            if row['connected']:
                disconnected_at = None
            elif disconnected_at is None:
                disconnected_at = time.monotonic()
            log.write(json.dumps(row, ensure_ascii=False)+'\n'); log.flush()
            pending = ROOT/'live-monitor.tmp'
            pending.write_text(json.dumps(row, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
            pending.replace(ROOT/'live-monitor.json')
            if disconnected_at is not None and time.monotonic()-disconnected_at >= 180:
                break
            time.sleep(5)


if __name__ == '__main__':
    main()
