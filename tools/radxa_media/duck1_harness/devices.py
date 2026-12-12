"""Only configured robot addresses may be selected by the operator."""
import json
from pathlib import Path

def configured():
    robots=json.loads((Path(__file__).resolve().parents[1]/'robots.json').read_text(encoding='utf8'))
    return {'duck'+n:dict(label=r['label'],base='http://'+r['host']+':8097',
                          rgbd='http://'+r['host']+':19543',profile=r['floor_profile'])
            for n,r in robots.items() if r.get('floor_profile')}
