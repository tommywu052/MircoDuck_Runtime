"""Same-origin access for a board's current LAN address and local SSH forward."""
import ipaddress

from aiohttp import web


def accepted_origin(request):
    endpoint = request.transport.get_extra_info('sockname') if request.transport else None
    if not endpoint:
        return None
    address = ipaddress.ip_address(endpoint[0])
    # Tailscale IPv4 uses shared address space, which is not is_private.
    tailscale_address = address in ipaddress.ip_network('100.64.0.0/10')
    if address.is_unspecified or not (address.is_private or tailscale_address):
        return None
    host = request.headers.get('Host', '')
    allowed = {f'{address}:{endpoint[1]}'}
    if address.is_loopback:
        allowed.update(request.app['hosts'])
    if host not in allowed:
        return None
    expected = 'http://' + host
    if request.headers.get('Origin') not in (None, expected):
        return None
    if request.headers.get('Sec-Fetch-Site') == 'cross-site':
        if not (request.method == 'GET' and request.path in ('/', '/index.html')
                and request.headers.get('Sec-Fetch-Mode') == 'navigate'
                and request.headers.get('Sec-Fetch-Dest') == 'document'):
            return None
    return expected


@web.middleware
async def board_only(request, handler):
    origin = accepted_origin(request)
    if origin is None:
        raise web.HTTPForbidden(text='Use this Duck\'s local network address')
    request['trusted_origin'] = origin
    return await handler(request)
