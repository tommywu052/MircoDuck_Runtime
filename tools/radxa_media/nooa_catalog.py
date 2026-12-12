"""Discover planning models from the operator's authenticated Inference Hub."""
import json
import threading
import time
from urllib.request import Request, urlopen


# Both archived paired-backpack runs independently verified image grounding on this Hub ID.
VERIFIED_VISION = 'nvidia/nvidia/nemotron-nano-12b-v2-vl'


FAST_VISION = 'gcp/google/gemini-3.1-flash-lite'


class HubCatalog:
    def __init__(self, config):
        self.config = config
        self.models = ()
        self.vision_modes = {}
        self.warning = ''
        self.expires = 0
        self.lock = threading.Lock()

    def read(self, refresh=False):
        with self.lock:
            if refresh or time.monotonic() >= self.expires:
                try:
                    req = Request(self.config.api_base + '/models',
                                  headers={'Authorization': 'Bearer ' + self.config.api_key})
                    with urlopen(req, timeout=8) as res:
                        rows = json.load(res)['data']
                    models = sorted({r['id'] for r in rows if isinstance(r.get('id'), str)
                                     and r.get('mode') in ('chat', 'responses')})
                    if not models:
                        raise ValueError('Empty Hub catalog')
                    self.models = tuple(models)
                    root = self.config.api_base.rstrip('/').removesuffix('/v1')
                    metadata = Request(root + '/model_group/info', headers=req.headers)
                    available = {row['id']: row['mode'] for row in rows if row.get('id') in self.models}
                    verified = {k: v for k, v in available.items() if k == VERIFIED_VISION}
                    try:
                        with urlopen(metadata, timeout=8) as res:
                            groups = json.load(res)['data']
                        marked = {g['model_group'] for g in groups if g.get('supports_vision') is True}
                        self.vision_modes = {k: v for k, v in available.items() if k in marked or k in verified}
                    except (OSError, ValueError, KeyError) as exc:
                        self.vision_modes = verified
                        raise ValueError('Hub image capability metadata unavailable') from exc
                    self.expires = time.monotonic() + 300
                    self.warning = ''
                except (OSError, ValueError, KeyError) as exc:
                    self.warning = '無法更新 Hub 模型清單（' + type(exc).__name__ + '）'
                    self.expires = time.monotonic() + 10
            return dict(models=self.models, default=self.config.model, warning=self.warning,
                        vision_models=sorted(self.vision_modes),
                        vision_auto=self.auto_pair(),
                        vision_default=VERIFIED_VISION if VERIFIED_VISION in self.vision_modes else next(iter(sorted(self.vision_modes)), None),
                        vision_verified_id=VERIFIED_VISION if VERIFIED_VISION in self.vision_modes else None)

    def auto_pair(self):
        if FAST_VISION in self.vision_modes and VERIFIED_VISION in self.vision_modes:
            return dict(primary=FAST_VISION, confirm=VERIFIED_VISION)
        return None

    def select(self, requested=None, advertised=False):
        selected = self.config.model if requested is None else requested
        # UI submission can use the already displayed inventory. The transport
        # checks membership again immediately before a real model call.
        if advertised and selected in self.models:
            return selected
        data = self.read()
        if selected not in data['models']:
            if data['warning'] and not data['models'] and selected == self.config.model:
                return selected
            raise ValueError('所選模型不在 Hub 對話模型清單')
        return selected

    def select_vision(self, requested=None, advertised=False):
        if advertised and requested and requested in self.vision_modes:
            return requested
        data = self.read()
        selected = data['vision_default'] if requested is None else requested
        if selected is not None and selected not in data['vision_models']:
            raise ValueError('所選模型未確認支援 Hub 圖片輸入')
        return selected
