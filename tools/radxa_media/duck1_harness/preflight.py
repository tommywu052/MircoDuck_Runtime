"""Read-only Duck 1 field check. Also runs on the board using stock Python 3."""
import json
import hashlib
import math
import platform
import sys
from pathlib import Path
from urllib.request import Request, urlopen

PROFILE = 'duck1-floor-22cm-v1'
GATEWAY = 'http://127.0.0.1:8097'


def finite(x):
    return type(x) in (int, float) and math.isfinite(x)


def inspect_status(data,expected_profile=PROFILE):
    voice = data.get('voice') or {}
    motion = voice.get('radxa_motion') or {}
    autod = data.get('autod') or {}
    obs = autod.get('obstacle_safety') or {}
    profile = obs.get('floor_profile')
    age, sensor_age = obs.get('front_age_s'), obs.get('sensor_age_s')
    gap = obs.get('front_gap_m')
    fresh = (obs.get('enabled') is True and obs.get('fresh') is True and
             finite(age) and 0 <= age <= .9 and finite(sensor_age) and 0 <= sensor_age <= .25 and
             finite(gap) and gap >= 0)
    identity = profile == expected_profile
    issues = []
    if not identity: issues.append('實機回報的校正識別與所選裝置不符')
    if motion.get('connected') is not True: issues.append('板端運動服務未連線')
    if motion.get('pad_connected') is not False: issues.append('手柄使用中或狀態未知')
    if 'active' not in autod or autod['active'] is not None and autod['active'] is not False: issues.append('巡航使用中或狀態未知')
    if voice.get('mode') != 'disabled': issues.append('語音控制使用中或狀態未知')
    game=voice.get('visual_game') or {}
    if game.get('state') in ('starting','active'):
        owner='追紅點' if game.get('mode')=='laser' else '板端視覺追蹤'
        issues.append(f'{owner}已啟動並占用動作控制權，請結束該模式後再執行任務')
    last=autod.get('last_result') or {}
    return dict(matched=identity, profile=profile, ready=not issues, issues=issues,
                cruise_last={k:last.get(k) for k in ('id','result','cleanup_errors')},
                frame_id=((autod.get('navigation') or {}).get('obstacle') or {}).get('seq'),
                policy=motion.get('policy'), front_cm=round(gap*100,2) if fresh else None,
                sensor_age_s=sensor_age, front_age_s=age, forward_allowed=obs.get('translation_allowed') is True,
                turn_allowed=obs.get('turn_allowed') is True, stop_m=obs.get('stop_m'),
                board_reason=obs.get('reason'), raw_front_cm=round(gap*100,2) if finite(gap) and gap>=0 else None,
                pad_connected=motion.get('pad_connected'),bounded_move_ms=data.get('bounded_move_ms'),
                near_pulse_ms=data.get('near_pulse_ms'),control_snapshot=data.get('control_snapshot'))


def probe(base=GATEWAY,profile=PROFILE):
    req = Request(base+'/api/status',headers={'Accept':'application/json'})
    with urlopen(req,timeout=5) as res:
        return inspect_status(json.load(res),profile)


def board_policies():
    """Identify the config the running robotd was launched with, not a saved backup."""
    if not Path('/proc').is_dir():return {}
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            if (proc/'comm').read_text().strip()!='robotd':continue
            argv=(proc/'cmdline').read_bytes().decode().strip('\0').split('\0')
            arg=next((a.split('=',1)[-1] for a in argv[1:] if a.endswith('.toml')),None)
            if not arg:return {'verified':False,'reason':'robotd 未公開設定檔路徑'}
            config=Path(arg)
            if not config.is_absolute():config=(proc/'cwd')/config
            import tomllib
            raw=config.read_bytes()
            section=tomllib.loads(raw.decode())['policy']
            paths={}
            disabled=[]
            def visit(group,prefix):
                for key,value in group.items():
                    if isinstance(value,dict):visit(value,prefix+key+'.')
                    elif value=='none':
                        disabled.append(prefix+key)
                    elif isinstance(value,str) and value.endswith('.onnx'):
                        p=Path(value)
                        if not p.is_absolute():p=(proc/'cwd')/p
                        paths[prefix+key]={'path':str(p.resolve()),'sha256':hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else None}
            visit(section,'')
            return dict(config=str(config.resolve()),config_sha256=hashlib.sha256(raw).hexdigest(),
                        configured_models=paths,explicitly_disabled=disabled)
        except (ImportError,KeyError,OSError,ValueError) as exc:return {'verified':False,'reason':str(exc)}
    return {'verified':False,'reason':'未能辨認 robotd 程序'}


if __name__ == '__main__':
    try:
        result=probe()
    except (OSError,ValueError) as exc:
        result=dict(matched=False,ready=False,issues=['8097 狀態無法讀取 ('+type(exc).__name__+')'])
    print(json.dumps(dict(host=platform.node(),policies=board_policies(),**result),ensure_ascii=False,indent=2))
    sys.exit(0 if result['matched'] else 1)

