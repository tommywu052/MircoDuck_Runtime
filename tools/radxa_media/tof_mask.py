"""Robot-local, reversible exclusion of confirmed body occlusions. Raw frames stay intact."""
import json
from pathlib import Path


class ToFMask:
    def __init__(self, path=None):
        self.path = Path(path) if path else None
        self.value = {'enabled': False, 'cells': []}
        if self.path and self.path.exists():
            self.value = self.validate(json.loads(self.path.read_text(encoding='utf-8')))

    @staticmethod
    def validate(value):
        if not isinstance(value, dict) or type(value.get('enabled')) is not bool:
            raise ValueError('enabled must be boolean')
        cells = value.get('cells')
        if not isinstance(cells, list) or any(type(i) is not int or not 0 <= i < 64 for i in cells):
            raise ValueError('cells must be raw zone indices 0..63')
        return {'enabled': value['enabled'], 'cells': sorted(set(cells))}

    def save(self, value):
        value = self.validate(value)
        if self.path:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_suffix('.tmp')
            temporary.write_text(json.dumps(value), encoding='utf-8')
            temporary.replace(self.path)
        self.value = value

    def metadata(self):
        return {**self.value, 'cells': list(self.value['cells'])}
