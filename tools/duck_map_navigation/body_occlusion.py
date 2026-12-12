"""Use this robot's confirmed structural mask without changing raw frames."""
from functools import lru_cache
import json
import os
from pathlib import Path

LEGACY_CELLS=(7,15,23)


@lru_cache(maxsize=8)
def _read(path,mtime_ns,size):
    value=json.loads(Path(path).read_text(encoding='utf-8'))
    cells=value.get('cells')
    if type(value.get('enabled')) is not bool or not isinstance(cells,list):
        raise ValueError('Invalid robot body mask')
    if any(type(i) is not int or not 0<=i<64 for i in cells):
        raise ValueError('Invalid robot body mask zone')
    return tuple(sorted(set(cells))) if value['enabled'] else ()


def body_occlusion_cells():
    configured=os.environ.get('DUCK_TOF_BODY_MASK')
    path=Path(configured or '/var/lib/radxa-voice/body-mask.json')
    try:stat=path.stat()
    except FileNotFoundError:
        if configured:raise
        return LEGACY_CELLS
    return _read(str(path),stat.st_mtime_ns,stat.st_size)
