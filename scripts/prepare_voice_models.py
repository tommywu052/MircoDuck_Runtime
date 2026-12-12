"""Explicitly provision pinned ONNX wake/VAD assets; verify before publishing each file."""
import argparse
import hashlib
import json
from pathlib import Path
from urllib.request import urlopen

BASE = 'https://github.com/dscripka/openWakeWord/releases/download/v0.5.1/'
MODELS = {
    'hey_jarvis_v0.1.onnx': '94a13cfe60075b132f6a472e7e462e8123ee70861bc3fb58434a73712ee0d2cb',
    'melspectrogram.onnx': 'ba2b0e0f8b7b875369a2c89cb13360ff53bac436f2895cced9f479fa65eb176f',
    'embedding_model.onnx': '70d164290c1d095d1d4ee149bc5e00543250a7316b59f31d056cff7bd3075c1f',
    'silero_vad.onnx': 'a35ebf52fd3ce5f1469b2a36158dba761bc47b973ea3382b3186ca15b1f5af28',
}


def prepare(destination):
    destination.mkdir(parents=True, exist_ok=True)
    records = {}
    for name, expected in MODELS.items():
        path = destination / name
        if path.is_file():
            data = path.read_bytes()
        else:
            with urlopen(BASE + name, timeout=60) as response:
                data = response.read(20_000_001)
        if not 10_000 < len(data) <= 20_000_000 or hashlib.sha256(data).hexdigest() != expected:
            raise ValueError(f'Model size/digest mismatch: {name}')
        if not path.exists():
            pending = path.with_suffix('.pending')
            pending.write_bytes(data)
            pending.replace(path)
        records[name] = {'source': BASE + name, 'sha256': expected}
    (destination / 'manifest.json').write_text(json.dumps(records, indent=2) + '\n', encoding='utf-8')
    print('Prepared and verified four ONNX wake/VAD models')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path)
    prepare(parser.parse_args().destination)
