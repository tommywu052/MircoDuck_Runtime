"""Cross-check the odometric approach with the previously identified ToF surface."""
import statistics

from .preflight import finite


def grid(points):
    values=[None]*64
    for point in points:
        row,col=point.get('row'),point.get('col')
        if type(row) is int and type(col) is int and 0<=row<8 and 0<=col<8:
            values[8*row+col]=point.get('tof_mm')
    return values


def compare(origin, cells, sample, advance_cm, previous_pair):
    """A range change checks identity/progress; only stationary ranging accepts arrival."""
    if not sample or not previous_pair:return None
    rgb,depth=sample.get('frame_id'),sample.get('tof_frame_id')
    if not all(type(n) is int for n in (rgb,depth,*previous_pair)):return None
    if rgb<=previous_pair[0] or depth<=previous_pair[1]:return None
    before,now=origin.get('tof_mm') or [],sample.get('tof_mm') or []
    if len(before)!=64 or len(now)!=64:return None
    indices={8*r+c for r,c in cells if 0<=r<8 and 0<=c<8}
    changes={i:(before[i]-now[i])/10 for i in indices
             if finite(before[i]) and before[i]>0 and finite(now[i]) and now[i]>0}
    # A lone ray, or a small cluster inside a much larger conflicting surface,
    # cannot extend the current walk. Require one connected, agreeing majority.
    pending={i for i,d in changes.items() if abs(d-advance_cm)<=4.}
    while pending:
        component={pending.pop()}
        edges=list(component)
        while edges:
            i=edges.pop()
            neighbors={j for j in pending if abs(i//8-j//8)+abs(i%8-j%8)==1}
            pending-=neighbors
            component.update(neighbors)
            edges.extend(neighbors)
        if len(component)>=3 and 2*len(component)>len(indices):
            return dict(frame_id=rgb,tof_frame_id=depth,cells=[divmod(i,8) for i in sorted(component)],
                        measured_gain_cm=statistics.median(changes[i] for i in component))
    return None
