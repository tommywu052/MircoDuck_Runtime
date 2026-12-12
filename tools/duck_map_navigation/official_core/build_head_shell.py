"""Build the support vertices of the closed head shell in the ToF mount frame."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
import trimesh

def rotation(element):
    quat=np.fromstring(element.attrib['quat'],sep=' ')
    return Rotation.from_quat(np.roll(quat,-1))

def position(element):
    return np.fromstring(element.attrib['pos'],sep=' ')

def hull(model):
    xml=ET.parse(model)
    tof=xml.find(".//site[@name='tof']")
    points=[]
    for name in ('top_head_shell','bottom_head_shell','face_part','soft_mouth_top'):
        geom=xml.find(f".//worldbody//geom[@mesh='{name}']")
        asset=xml.find(f".//asset/mesh[@file='{name}.stl']")
        mesh=trimesh.load_mesh(model.parent/xml.find('compiler').get('meshdir','')/asset.attrib['file'])
        head=rotation(geom).apply(mesh.vertices)+position(geom)
        points.extend(rotation(tof).inv().apply(head-position(tof)))
    points=np.unique(np.round(points,7),axis=0)
    return points[ConvexHull(points).vertices].astype('<f4')

if __name__=='__main__':
    hull(Path(sys.argv[1])).tofile(Path(__file__).with_name('head-shell-hull.bin'))
