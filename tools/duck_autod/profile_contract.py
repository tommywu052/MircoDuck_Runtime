"""Check an offline robotd snapshot against the existing deployment contract."""
import math
import tomllib


def check(profile, config):
    cfg=tomllib.loads(config.read_text(encoding='utf-8'))
    policy=cfg['policy']; defaults=profile['runtime']['resolved_defaults']
    home=policy.get('home',[])
    if len(home)!=15:raise ValueError('Snapshot must contain all 15 servo HOME values')
    actual=[math.radians(x) for x in home[:9]+home[10:]]
    if any(not math.isfinite(a) or abs(a-b)>1e-9 for a,b in zip(actual,profile['home_rad'])):
        raise ValueError('Snapshot HOME differs from deployment profile')
    expected={'gain':profile['firmware_gain'],
        'head_lowpass':profile['filter']['head_alpha'],
        'legs_lowpass':profile['filter']['legs_alpha'],
        'action_scale':profile['roles']['walk']['scale'],
        'standing_action_scale':profile['roles']['stand']['scale'],
        'ground_pick_action_scale':profile['roles']['ground_pick']['scale'],
        'ground_pick_period':profile['roles']['ground_pick']['period_s'],
        'roulade_action_scale':profile['roles']['roulade']['scale'],
        'roulade_duration':profile['roles']['roulade']['duration_s']}
    for key,value in expected.items():
        actual=policy.get(key,defaults.get(key,1.))
        if actual!=value:raise ValueError(f'Snapshot {key} differs from deployment profile')
    if cfg.get('control',{}).get('hz')!=profile['control_hz']:
        raise ValueError('Snapshot control frequency differs from deployment profile')
    return True
