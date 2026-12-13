#!/usr/bin/env python3
"""Decimate the CAD meshes in cavex/meshes in place.

The Inventor export is ~1M triangles across all links, which renders at a few
fps in RViz/Lichtblick/MuJoCo without a GPU. Run this after every re-export
(after patch_urdf.py, which fits the collision boxes to the full-res STLs):

    python openshc_ws/src/cavex/scripts/decimate_meshes.py [--faces 10000]

Every .STL and .dae with more than --faces triangles is cut down to about that
many. Meshes already under the target are left alone, so re-running is safe.

.dae files (coloured visuals) hold one <triangles> block per colour. Each block
is decimated on its own with its share of the face budget, so colours stay on
the faces they belong to. Material/effect definitions are kept as they are.

Needs fast-simplification (not in the container; run it on the host):
    pip install fast-simplification numpy
"""
import argparse
import os
import re
import struct

import fast_simplification
import numpy as np

MESHES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'meshes')


def weld(tri_pts):
    """(n, 3, 3) triangle corners -> unique points (m, 3), faces (n, 3)."""
    flat = tri_pts.reshape(-1, 3)
    pts, inv = np.unique(np.round(flat, 9), axis=0, return_inverse=True)
    faces = inv.reshape(-1, 3)
    keep = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    return pts, faces[keep]


def decimate(pts, faces, target):
    if len(faces) <= target:
        return pts, faces
    p, f = fast_simplification.simplify(pts.astype(np.float32), faces.astype(np.int32),
                                        target_count=int(target))
    return p.astype(float), f


def face_normals(pts, faces):
    n = np.cross(pts[faces[:, 1]] - pts[faces[:, 0]], pts[faces[:, 2]] - pts[faces[:, 0]])
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-20)


# ---------------------------------------------------------------- STL

def read_stl(path):
    data = open(path, 'rb').read()
    if data[:5] == b'solid' and b'facet' in data[:300]:
        v = [list(map(float, l.split()[1:])) for l in data.decode().splitlines()
             if l.strip().startswith('vertex')]
        return data[:80].ljust(80, b' '), np.array(v).reshape(-1, 3, 3)
    n = struct.unpack('<I', data[80:84])[0]
    rec = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    return data[:80], np.frombuffer(data[84:84 + n * 50], dtype=rec)['v'].reshape(-1, 3, 3).astype(float)


def write_stl(path, header, pts, faces):
    rec = np.zeros(len(faces), dtype=[('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    rec['n'] = face_normals(pts, faces)
    rec['v'] = pts[faces].reshape(-1, 9)
    with open(path, 'wb') as f:
        f.write(header + struct.pack('<I', len(faces)) + rec.tobytes())


def do_stl(path, target):
    header, tris = read_stl(path)
    if len(tris) <= target:
        return len(tris), len(tris)
    pts, faces = decimate(*weld(tris), target)
    write_stl(path, header, pts, faces)
    return len(tris), len(faces)


# ---------------------------------------------------------------- COLLADA
# Only the layout Inv2URDF writes is handled: one geometry with a POSITION
# source, a NORMAL source and <triangles material=...> blocks whose <p> holds
# (vertex, normal) index pairs.

def floats(text, array_id):
    m = re.search(r'<float_array id="%s"[^>]*>([^<]*)</float_array>' % re.escape(array_id), text)
    return np.array(m.group(1).split(), dtype=float)


def do_dae(path, target):
    text = open(path).read()
    positions = floats(text, 'mesh-positions-array').reshape(-1, 3)
    groups = []  # (material, (n, 3, 3) corners)
    for m in re.finditer(r'<triangles material="([^"]+)" count="(\d+)">(.*?)</triangles>', text, re.S):
        inputs = re.findall(r'<input semantic="(\w+)"[^>]*offset="(\d+)"', m.group(3))
        stride = max(int(o) for _, o in inputs) + 1
        voff = int(dict(inputs)['VERTEX'])
        idx = np.array(re.search(r'<p>([^<]*)</p>', m.group(3)).group(1).split(), dtype=np.int64)
        groups.append((m.group(1), positions[idx.reshape(-1, stride)[:, voff]].reshape(-1, 3, 3)))

    total = sum(len(t) for _, t in groups)
    if total <= target:
        return total, total

    # Split the budget by face count, but give every colour enough to keep its shape.
    out = []
    for mat, tris in groups:
        share = max(int(target * len(tris) / total), min(len(tris), 200))
        out.append((mat, *decimate(*weld(tris), share)))

    # One shared position array, one normal per face (as the exporter does).
    all_pts, all_nrm, blocks, base, nbase = [], [], [], 0, 0
    for mat, pts, faces in out:
        all_pts.append(pts)
        all_nrm.append(face_normals(pts, faces))
        vi = faces + base
        ni = np.repeat(np.arange(len(faces)) + nbase, 3).reshape(-1, 3)
        p = np.stack([vi, ni], axis=2).reshape(-1)
        blocks.append(
            '      <triangles material="%s" count="%d">\n'
            '        <input semantic="VERTEX" source="#mesh-vertices" offset="0"/>\n'
            '        <input semantic="NORMAL" source="#mesh-normals" offset="1"/>\n'
            '        <p>%s</p>\n'
            '      </triangles>\n' % (mat, len(faces), ' '.join(map(str, p))))
        base += len(pts)
        nbase += len(faces)
    P, N = np.vstack(all_pts), np.vstack(all_nrm)

    def source(name, arr):
        return ('      <source id="mesh-%s">\n'
                '        <float_array id="mesh-%s-array" count="%d">%s</float_array>\n'
                '        <technique_common><accessor source="#mesh-%s-array" count="%d" stride="3">'
                '<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>'
                '</accessor></technique_common>\n'
                '      </source>\n' % (name, name, arr.size,
                                      ' '.join('%.9g' % x for x in arr.reshape(-1)), name, len(arr)))

    geom = ('\n    <geometry id="mesh" name="mesh"><mesh>\n'
            + source('positions', P) + source('normals', N)
            + '      <vertices id="mesh-vertices"><input semantic="POSITION" source="#mesh-positions"/></vertices>\n'
            + ''.join(blocks) + '    </mesh></geometry>\n  ')
    text = re.sub(r'(<library_geometries>).*?(</library_geometries>)',
                  lambda m: m.group(1) + geom + m.group(2), text, count=1, flags=re.S)
    open(path, 'w').write(text)
    return total, nbase


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--faces', type=int, default=10000, help='target triangles per mesh')
    ap.add_argument('--dir', default=MESHES)
    args = ap.parse_args()
    for name in sorted(os.listdir(args.dir)):
        path = os.path.join(args.dir, name)
        ext = name.lower().rsplit('.', 1)[-1]
        if ext not in ('stl', 'dae'):
            continue
        before, after = (do_stl if ext == 'stl' else do_dae)(path, args.faces)
        print('%-22s %7d -> %6d faces%s' % (name, before, after, '' if after < before else '  (kept)'))


if __name__ == '__main__':
    main()
