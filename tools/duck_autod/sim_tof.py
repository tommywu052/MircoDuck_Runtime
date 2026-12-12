"""Environmental ToF rays; robot contact proxies are not optical surfaces.

The existing Duck structural zone mask is still applied by adapt_frame. This
does not model additional optical self-occlusion by the robot's visual meshes.
"""
import math


def environment_ray(query, origin, direction, maximum=4.):
    hits=[];proxies=[]
    def collect(hit):
        distance=float(hit.distance)
        if str(hit.rigid_body).startswith('/duck/'):
            proxies.append(distance)
        else:
            hits.append(distance)
        return True
    query.raycast_all(origin,direction,maximum,collect)
    if not hits:return None,255,proxies
    distance=min(hits)
    # An invalid/inside-shape hit must never be advertised as clear space.
    if not math.isfinite(distance) or distance<=0:return None,0,proxies
    return distance,5,proxies
