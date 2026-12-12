"""Dependency-light Isaac client for the local visual inference bridge."""
import base64
import io
import json
import urllib.request
import urllib.error

from core import target

SCHEMA = {'type': 'object', 'additionalProperties': False, 'properties': {
    'found': {'type': 'boolean'}, 'confidence': {'type': 'number', 'minimum': 0, 'maximum': 1},
    'candidate_id': {'type':'integer','minimum':-1,'maximum':9},
    'box': {'type': 'array', 'items': {'type': 'number','minimum':0,'maximum':1}, 'minItems': 4, 'maxItems': 4},
    'description': {'type': 'string'}}, 'required': ['found', 'confidence', 'candidate_id', 'box', 'description']}


def ground(image, goal='走到門口', model=None, bridge_url='http://127.0.0.1:19561/api/ground', *, metadata=None, run=None, step=None):
    from PIL import Image
    if not isinstance(image, Image.Image):
        image = Image.fromarray(image)
    buf = io.BytesIO(); image.convert('RGB').save(buf, format='JPEG', quality=90)
    data = {'image':base64.b64encode(buf.getvalue()).decode(), 'goal':goal,'run':run,'step':step}
    req = urllib.request.Request(bridge_url, data=json.dumps(data).encode(),
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=70) as response:
            result = json.load(response)
    except urllib.error.HTTPError as exc:
        raise RuntimeError('視覺辨識服務失敗；本輪不移動，未切回 Azure') from None
    raw = result['raw']
    parsed = target(raw)
    if metadata is not None:
        metadata.update({k:result.get(k) for k in ('provider','model','usage','request_id','request_sent')})
    return parsed, raw, result['latency_s']
