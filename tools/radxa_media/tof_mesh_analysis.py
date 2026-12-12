"""Offline geometric sight-line study; never connects to the robot.

Uses original MJCF part transforms and nominal ToF site. Rays are straight
lines: results do not model IR transmission, scattering, or cover crosstalk.
"""
from pathlib import Path
import json
import hashlib
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / 'tmp/xgoduck_rl_review/src/mjlab_microduck/robot/microduck'
OUT = ROOT / 'output/radxa_media/tof-mesh-analysis'
OUT.mkdir(parents=True, exist_ok=True)
xml = ET.parse(MODEL / 'robot_allcollisions.xml')
body = xml.find('.//body[@name="jaw_soft"]')
origin = np.fromstring(body.find('site[@name="tof"]').get('pos'), sep=' ')
names = ['face_part', 'noenoeil', 'top_head_shell', 'bottom_head_shell']
meshes = {}
provenance = {}
for name in names:
    source = MODEL / 'assets' / (name + '.stl')
    mesh = trimesh.load(source)
    geom = next(g for g in body.findall('geom') if g.get('mesh') == name)
    q = np.fromstring(geom.get('quat'), sep=' ')
    rot = Rotation.from_quat([*q[1:], q[0]]).as_matrix()
    pos = np.fromstring(geom.get('pos'), sep=' ')
    jaw = mesh.vertices @ rot.T + pos
    # Local plot coordinates: duck-left, up, forward, all millimetres.
    v = (jaw - origin) * 1000
    mesh.vertices = np.column_stack([v[:, 1], v[:, 0], -v[:, 2]])
    meshes[name] = mesh
    provenance[name] = {'path': str(source.relative_to(ROOT)),
                        'sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
                        'sensor_relative_bounds_mm': mesh.bounds.tolist()}

def cast(orig, directions):
    result = np.full((len(directions), len(names)), np.inf)
    for k, name in enumerate(names):
        locations, indices, _ = meshes[name].ray.intersects_location(
            np.broadcast_to(orig, directions.shape), directions, multiple_hits=True)
        if len(indices):
            distance = np.linalg.norm(locations - orig, axis=1)
            good = distance > 1e-4
            np.minimum.at(result[:, k], indices[good], distance[good])
    return result

def rays(hfov, vfov, n):
    # Equal projected-area samples; 8x8 is an approximation, not exact SPAD ROI.
    x = np.linspace(-np.tan(np.deg2rad(hfov/2)), np.tan(np.deg2rad(hfov/2)), n)
    y = np.linspace(np.tan(np.deg2rad(vfov/2)), -np.tan(np.deg2rad(vfov/2)), n)
    xx, yy = np.meshgrid(x, y)
    d = np.column_stack([xx.ravel(), yy.ravel(), np.ones(n*n)])
    return d / np.linalg.norm(d, axis=1)[:, None]

report = {'model': str(MODEL.relative_to(ROOT)), 'nominal_site_jaw_m': origin.tolist(),
          'parts': provenance, 'assumptions': [
              'Forward is jaw -Z; up jaw +X; duck-left jaw +Y.',
              'The MJCF site is a nominal sensor centre, not a surveyed Rx pupil.',
              'No cap geometry or 940nm material response is available.',
              'Geometric rays do not establish cover crosstalk or a sensor fault.'],
          'sweep': []}
# Register the workspace's print meshes against the MJCF face/eye meshes.
# Units differ (mm versus m), as do the axis conventions.
cad_rot = np.array([[0., -1., 0.], [0., 0., 1.], [-1., 0., 0.]])
raw_face = trimesh.load(MODEL/'assets/face_part.stl')
cad_face = trimesh.load(ROOT/'cad/parts/face_part.stl')
cad_translation = cad_face.bounds.mean(axis=0) - raw_face.bounds.mean(axis=0) @ cad_rot.T * 1000
from scipy.spatial import cKDTree
report['workspace_mesh_registration'] = {'translation_mm': cad_translation.tolist(), 'parts': {}}
for name in names:
    raw = trimesh.load(MODEL/'assets'/(name+'.stl'))
    cad = trimesh.load(ROOT/'cad/parts'/(name+'.stl'))
    nearest_vertex = cKDTree(cad.vertices).query(raw.vertices @ cad_rot.T * 1000 + cad_translation)[0]
    report['workspace_mesh_registration']['parts'][name] = {
        'nearest_vertex_max_mm': float(nearest_vertex.max()),
        'nearest_vertex_p95_mm': float(np.quantile(nearest_vertex, .95))}
for recess in [0, 1, 2, 3, 5, 8, 10]:
    for hfov, vfov, label in [(45, 45, 'detection'), (55.5, 61, 'collector_exclusion'), (65, 65, 'illumination_10pct')]:
        hits = cast(np.array([0., 0., -float(recess)]), rays(hfov, vfov, 33))
        report['sweep'].append({'recess_mm': recess, 'cone': label,
            'blocked_fraction': float(np.isfinite(hits.min(axis=1)).mean()),
            'part_intersection_fraction': {n: float(np.isfinite(hits[:, k]).mean()) for k, n in enumerate(names)}})

# Sensitivity to unknown Rx/Tx pupil position within the package.
report['pupil_sensitivity'] = []
for lateral in [-3, -2, 0, 2, 3]:
    for recess in [0, 2, 5]:
        hits = cast(np.array([float(lateral), 0., -float(recess)]), rays(45, 45, 33))
        report['pupil_sensitivity'].append({'lateral_mm': lateral, 'recess_mm': recess,
            'blocked_fraction': float(np.isfinite(hits.min(axis=1)).mean())})

report['approximate_zone_occlusion'] = {}
for recess in [0, 5, 8, 10]:
    # Grid rows top->bottom, columns duck-left->right.
    hit = np.isfinite(cast(np.array([0.,0.,-float(recess)]), rays(45,45,96)).min(axis=1))
    grid = hit.reshape(96,96).reshape(8,12,8,12).mean(axis=(1,3))[:, ::-1]
    report['approximate_zone_occlusion'][str(recess)] = np.round(grid,3).tolist()

report['nominal_central_ray_first_hit_mm'] = None
central_hits = cast(np.zeros(3), np.array([[0.,0.,1.]]))
if np.isfinite(central_hits).any():
    report['nominal_central_ray_first_hit_mm'] = float(central_hits.min())

fig, axes = plt.subplots(1, 2, figsize=(13, 6))
colors = ['#91765e', '#dfa900', '#52a8b4', '#888888']
for ax, vertical, title in [(axes[0], 0, 'Top projection: positive lateral = duck-left'),
                             (axes[1], 1, 'Side projection: positive vertical = up')]:
    for (name, mesh), color in zip(meshes.items(), colors):
        # Show edges of triangles near the sensor height/centre respectively.
        other = 1 if vertical == 0 else 0
        tri = mesh.triangles
        keep = (tri[:, :, other].min(axis=1) < 1) & (tri[:, :, other].max(axis=1) > -1)
        for t in tri[keep]:
            ax.plot(t[[0,1,2,0], vertical], t[[0,1,2,0], 2], color=color, lw=.45, alpha=.65)
        ax.plot([], [], color=color, label=name)
    for angle, style, label in [(22.5, '-', 'Detection +/-22.5 deg'),
                                ((27.75 if vertical == 0 else 30.5), '--', 'Rx exclusion')]:
        for sign in [-1, 1]:
            ax.plot([0, sign*60*np.tan(np.deg2rad(angle))], [0, 60], style,
                    color='#b92936', lw=1.6, label=label if sign==1 else None)
    ax.scatter([0], [0], color='black', s=25, label='Nominal ToF site')
    ax.set(xlim=(-35, 35), ylim=(-12, 60), xlabel='Lateral (mm)' if vertical==0 else 'Up (mm)',
           ylabel='Forward (mm)', title=title)
    ax.set_aspect('equal'); ax.grid(alpha=.2)
axes[1].legend(fontsize=8, loc='upper right')
fig.suptitle('Nominal assembly geometry; cover and actual sensor recess are unmeasured')
fig.tight_layout(); fig.savefig(OUT/'sight-cones.png', dpi=170); plt.close(fig)
(OUT/'results.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps({'sweep': report['sweep'], 'pupil_sensitivity': report['pupil_sensitivity']}, indent=2))
