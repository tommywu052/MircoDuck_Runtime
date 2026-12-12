"""Approximate zone-center projection; no RGB or robot-frame calibration implied."""
import math


def point_cloud(status, flip_x=False, flip_y=False):
    result = {'fresh': False, 'seq': None, 'frame_id': 'tof_optical_frame',
              'axes': 'x right, y down, z forward; metres', 'points': [],
              'model': 'nominal zone centres, axial depth; uncalibrated',
              'message': status.get('message', '')}
    frame = status.get('frame')
    fov = {'VL53L7CX': 60, 'VL53L5CX': 45}.get(status.get('sensor'))
    if not status.get('fresh') or not frame or fov is None:
        return result
    arrays = [frame.get(k, []) for k in ('distance_mm', 'status', 'nb_target_detected')]
    if frame.get('rows') != 8 or frame.get('cols') != 8 or any(len(a) != 64 for a in arrays):
        return result
    result.update(fresh=True, seq=frame.get('seq'), sensor=status['sensor'], fov_h_deg=fov, fov_v_deg=fov)
    mask = status.get('mask', {})
    excluded = set(mask.get('cells', [])) if mask.get('enabled') else set()
    result['masked_cells'] = sorted(excluded)
    for index, (mm, code, count) in enumerate(zip(*arrays)):
        if index in excluded or code != 5 or count <= 0 or not math.isfinite(mm) or mm <= 0:
            continue
        row, col = divmod(index, 8)
        # Equal angular zone centres are a visualization approximation, not lens calibration.
        ax = math.radians(((col + .5) / 8 - .5) * fov)
        ay = math.radians(((row + .5) / 8 - .5) * fov)
        z = mm / 1000
        result['points'].append({'x': (-1 if flip_x else 1)*z*math.tan(ax),
                                 'y': (-1 if flip_y else 1)*z*math.tan(ay),
                                 'z': z, 'row': row, 'col': col, 'status': code})
    return result
