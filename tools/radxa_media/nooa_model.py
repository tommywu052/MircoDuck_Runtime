"""Server-side model settings. Reuse Inference Hub credentials without copying them."""
from dataclasses import dataclass, field
import os
from pathlib import Path
from urllib.parse import urlsplit

HUB_MODEL = 'openai/openai/gpt-6.2-sol'
HUB_BASE = 'http://nv-ws-tommy.tail762218.ts.net:8787/v1'


@dataclass(frozen=True)
class ModelSettings:
    provider: str
    model: str
    api_base: str = field(default='', repr=False)
    api_key: str = field(default='', repr=False)

    def public(self):
        return {'provider': self.provider, 'model': self.model,
                'configured': bool(self.api_key and self.api_base) if self.provider == 'inference_hub' else bool(self.model)}


def settings(env=None):
    env = os.environ if env is None else env
    provider = env.get('DUCK_NOOA_PROVIDER', 'registry')
    if provider != 'inference_hub':
        if provider != 'registry':
            raise ValueError('Unknown NOOA provider')
        return ModelSettings(provider='registry', model=env.get('DUCK_NOOA_MODEL', ''))
    source = Path(env.get('DUCK_NOOA_HUB_ENV',
        str(Path(__file__).resolve().parents[3]/'nv_infer_hub/.env')))
    values = {}
    if source.is_file():
        for raw in source.read_text(encoding='utf-8-sig').splitlines():
            line = raw.strip()
            if not line or line.startswith('#') or '=' not in line:
                continue
            key, value = (part.strip() for part in line.split('=', 1))
            if len(value) >= 2 and value[0] == value[-1] and value[0] in ('"', "'"):
                value = value[1:-1]
            values[key] = value
    base = env.get('DUCK_NOOA_HUB_BASE') or env.get('NVIDIA_API_BASE') or values.get('NVIDIA_API_BASE') or HUB_BASE
    parsed = urlsplit(base)
    if (parsed.scheme not in ('http', 'https') or not parsed.hostname or parsed.username or
            parsed.password or parsed.query or parsed.fragment):
        raise ValueError('Invalid Inference Hub endpoint')
    return ModelSettings(provider='inference_hub',
        model=env.get('DUCK_NOOA_MODEL') or HUB_MODEL, api_base=base.rstrip('/'),
        api_key=env.get('NVIDIA_API_KEY') or values.get('NVIDIA_API_KEY', ''))


def public_settings():
    try:
        return settings().public()
    except (ValueError, OSError):
        return {'provider': 'unavailable', 'model': '', 'configured': False}
