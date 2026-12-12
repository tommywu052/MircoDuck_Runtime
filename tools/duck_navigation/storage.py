"""Atomic JSON with bounded retries for Windows readers/antivirus sharing locks."""
import json
from pathlib import Path
import time
import uuid


def save_json(path, value):
    path=Path(path)
    temporary=path.with_name(path.name+'.'+uuid.uuid4().hex+'.tmp')
    try:
        temporary.write_text(json.dumps(value,ensure_ascii=False,indent=2),encoding='utf-8')
        for attempt in range(20):
            try:
                temporary.replace(path)
                return
            except PermissionError:
                if attempt==19:raise
                time.sleep(.05)
    finally:
        try:temporary.unlink(missing_ok=True)
        except OSError:pass
