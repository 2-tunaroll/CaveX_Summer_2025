#!/usr/bin/env python3
"""Post-export fixes for the Inventor-generated cavex_urdf.urdf.

Re-exporting from Inventor overwrites robot/cavex_urdf.urdf, so re-run this
afterwards (it is safe to run more than once):

    python openshc_ws/src/cavex/scripts/patch_urdf.py [path/to/file.urdf] [--meshes DIR]

then decimate the meshes with scripts/decimate_meshes.py. --meshes (default
cavex/meshes) is where the export's meshes were copied to; a subfolder of
cavex/meshes such as meshes/oneleg keeps a second model next to the first.
Export the assembly posed at zero: nothing here corrects the pose.

What it changes:
  1. base_link: drop the geometry-less <visual>/<collision> (urdfdom rejects
     them) and the zero <inertial>. Also drop joints with no parent/child
     (newer exports add an empty base_link_joint, which MuJoCo rejects).
  2. Yaw the chassis +30 deg so +x points forward between AR and AL, matching
     the OpenSHC leg layout (AR -30, BR -90, CR -150, CL 150, BL 90, AL 30).
  3. Coxa axes 0 0 1 -> 0 0 -1 so a positive coxa angle is anticlockwise
     seen from above (femur/tibia already lift the leg for positive angles).
  4. continuous -> revolute with limits from OpenSHC hexapod21.yaml.
  5. Add a massless <leg>_foot frame at the end of each foot, x pointing
     outwards along the leg and z up at the zero pose.
  6. Replace the high-poly coxa/femur/tibia collision meshes with boxes
     fitted to each mesh: the smallest box over yaws about the joint axis
     (link z), so a bent link doesn't get a box that pokes past its foot.
  7. Add position transmissions and the gazebo_ros_control plugin.
  8. Point mesh URIs at package://cavex/meshes[/subfolder]/ (Inv2URDF names
     the package after the assembly, e.g. cavex_urdf or cavexONELEG) and name
     the robot cavex_urdf.
"""
import argparse
import math
import os
import re
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF = os.path.join(PKG, 'robot', 'cavex_urdf.urdf')
MESHES = os.path.join(PKG, 'meshes')

LEGS = ['AR', 'BR', 'CR', 'CL', 'BL', 'AL']
CHASSIS_YAW = math.pi / 6
# (lower, upper) in rad, from openshc_ws/.../config/hexapod21.yaml
LIMITS = {'coxa': (-1.3, 1.3), 'femur': (-1.57, 1.57), 'tibia': (-2.355, -0.1)}
VELOCITY = 5.0   # rad/s, max_vel in hexapod21.yaml
EFFORT = 4.0     # N m - placeholder, set to the real servo stall torque
BOX_LINKS = ['coxa', 'femur', 'tibia']


def fmt(v):
    return ' '.join(repr(float(round(x, 12))) if abs(x) > 1e-12 else '0' for x in v)


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_rpy(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(R[1, 0], R[0, 0])
    else:
        r = math.atan2(-R[1, 2], R[1, 1])
        y = 0.0
    return [r, p, y]


def origin_T(el):
    o = el.find('origin')
    xyz = [float(v) for v in o.get('xyz', '0 0 0').split()] if o is not None else [0, 0, 0]
    rpy = [float(v) for v in o.get('rpy', '0 0 0').split()] if o is not None else [0, 0, 0]
    T = np.eye(4)
    T[:3, :3] = rpy_to_R(*rpy)
    T[:3, 3] = xyz
    return T


def read_stl(path):
    data = open(path, 'rb').read()
    if data[:5] == b'solid' and b'facet' in data[:300]:
        pts = [list(map(float, l.split()[1:])) for l in data.decode().splitlines()
               if l.strip().startswith('vertex')]
        return np.array(pts)
    n = struct.unpack('<I', data[80:84])[0]
    rec = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    return np.frombuffer(data[84:84 + n * 50], dtype=rec)['v'].reshape(-1, 3).astype(float)


def min_box(v):
    """Yaw (about z) and box-frame bounds of the smallest-area box around v in xy."""
    best = None
    for yaw in np.radians(np.arange(-45, 45, 0.25)):
        p = v @ rpy_to_R(0, 0, yaw)               # points in the box frame
        lo, hi = p.min(0), p.max(0)
        area = (hi[0] - lo[0]) * (hi[1] - lo[1])
        if best is None or area < best[0] - 1e-12:
            best = (area, yaw, lo, hi)
    return best[1:]


def sub(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('urdf', nargs='?', default=URDF)
    ap.add_argument('--meshes', default=MESHES, help='mesh folder inside the cavex package')
    args = ap.parse_args()
    urdf, meshes = args.urdf, os.path.abspath(args.meshes)
    uri = 'package://cavex/' + os.path.relpath(meshes, PKG).replace(os.sep, '/') + '/'
    tree = ET.parse(urdf, ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    robot = tree.getroot()
    links = {l.get('name'): l for l in robot.findall('link')}
    joints = {j.get('name'): j for j in robot.findall('joint')}

    if f'{LEGS[0]}_foot' in links:
        print('already patched, nothing to do')
        return

    # 1. base_link
    base = links['base_link']
    for tag in ('inertial', 'visual', 'collision'):
        for el in base.findall(tag):
            base.remove(el)
    base.text = None
    for j in robot.findall('joint'):
        if not j.find('parent').get('link') or not j.find('child').get('link'):
            robot.remove(j)
    robot.insert(0, ET.Comment(
        ' Exported from Inventor by Inv2URDF, then post-processed by '
        'scripts/patch_urdf.py (re-run it after every re-export). '))

    # 2. chassis yaw
    joints['cavex_chassis_1_joint'].find('origin').set('rpy', fmt([0, 0, CHASSIS_YAW]))
    for j in robot.findall('joint'):
        if j.get('type') == 'fixed' and j.find('axis') is not None:
            j.remove(j.find('axis'))  # axis is meaningless on fixed joints

    # 3 + 4. coxa axis sign, limits
    for leg in LEGS:
        for seg, (lo, hi) in LIMITS.items():
            j = joints[f'{leg}_{seg}_joint']
            j.set('type', 'revolute')
            if seg == 'coxa':
                j.find('axis').set('xyz', '0 0 -1')
            for old in j.findall('limit'):
                j.remove(old)
            sub(j, 'limit', lower=lo, upper=hi, effort=EFFORT, velocity=VELOCITY)

    # world transforms at the zero pose (after the chassis yaw)
    child_joint = {j.find('child').get('link'): j for j in robot.findall('joint')}
    W = {}

    def world(name):
        if name not in W:
            j = child_joint.get(name)
            W[name] = np.eye(4) if j is None else world(j.find('parent').get('link')) @ origin_T(j)
        return W[name]

    # 5. foot frames
    for leg in LEGS:
        tip = f'{leg}_tip'
        Wt = world(tip)
        v = read_stl(os.path.join(meshes, f'{tip}.STL'))
        vw = (Wt[:3, :3] @ v.T).T + Wt[:3, 3]
        out = Wt[:2, 3] / np.linalg.norm(Wt[:2, 3])          # outward leg direction
        rad = vw[:, :2] @ out
        end = vw[rad > rad.max() - 0.0005]                     # cap of the foot
        p = np.r_[out * rad.max(), end[:, 2].mean()]           # foot end point
        R_des = np.column_stack([np.r_[out, 0], np.r_[-out[1], out[0], 0], [0, 0, 1]])
        R_rel = Wt[:3, :3].T @ R_des
        p_rel = Wt[:3, :3].T @ (p - Wt[:3, 3])

        foot = ET.Element('link', name=f'{leg}_foot')
        robot.insert(list(robot).index(links[tip]) + 1, foot)
        fj = ET.Element('joint', name=f'{leg}_foot_joint', type='fixed')
        sub(fj, 'origin', xyz=fmt(p_rel), rpy=fmt(R_to_rpy(R_rel)))
        sub(fj, 'parent', link=tip)
        sub(fj, 'child', link=f'{leg}_foot')
        robot.insert(list(robot).index(joints[f'{tip}_joint']) + 1, fj)

    # 6. box collisions
    for leg in LEGS:
        for seg in BOX_LINKS:
            link = links[f'{leg}_{seg}']
            col = link.find('collision')
            mesh = col.find('geometry/mesh')
            v = read_stl(os.path.join(meshes, mesh.get('filename').split('/')[-1]))
            yaw, lo, hi = min_box(v)
            Rz = rpy_to_R(0, 0, yaw)
            col.find('origin').set('xyz', fmt(Rz @ ((lo + hi) / 2)))
            col.find('origin').set('rpy', fmt([0, 0, yaw]))
            geom = col.find('geometry')
            geom.remove(mesh)
            sub(geom, 'box', size=fmt(hi - lo))

    # 7. transmissions + gazebo_ros_control
    for leg in LEGS:
        for seg in LIMITS:
            name = f'{leg}_{seg}'
            t = sub(robot, 'transmission', name=f'{name}_transmission')
            ET.SubElement(t, 'type').text = 'transmission_interface/SimpleTransmission'
            jj = sub(t, 'joint', name=f'{name}_joint')
            ET.SubElement(jj, 'hardwareInterface').text = 'hardware_interface/PositionJointInterface'
            a = sub(t, 'actuator', name=f'{name}_motor')
            ET.SubElement(a, 'hardwareInterface').text = 'hardware_interface/PositionJointInterface'
            ET.SubElement(a, 'mechanicalReduction').text = '1'
    g = sub(robot, 'gazebo')
    p = sub(g, 'plugin', name='gazebo_ros_control', filename='libgazebo_ros_control.so')
    ET.SubElement(p, 'robotNamespace').text = '/cavex'

    # 8. Inv2URDF names the package after the assembly; this one is cavex
    robot.set('name', 'cavex_urdf')
    for mesh in robot.iter('mesh'):
        mesh.set('filename', re.sub(r'^package://[^/]+/meshes/', uri,
                                    mesh.get('filename')))

    ET.indent(tree, space='  ')
    tree.write(urdf, encoding='utf-8', xml_declaration=True)
    print('patched', urdf)


if __name__ == '__main__':
    sys.exit(main())
