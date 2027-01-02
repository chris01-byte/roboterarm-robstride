#!/usr/bin/env python3
"""Build the arm model from the measured STEP data.

Reads cad_reference.json and the link_<n>.npz files written by measure_step.py
and writes into the description package

  urdf/roboterarm.xacro          macro with links, joints, limits, collision bodies
  meshes/visual/<link>.stl       simplified meshes, link frame, metres
  config/cad_reference.json      copy of the measured values the tests compare against

Joint names, zero pose, directions and limits are set in JOINTS below and must
match contracts/gelenke.md.

usage: python build_model.py <measure_dir> <package_dir>
"""
import json
import math
import os
import re
import shutil
import struct
import sys

import numpy as np

# file frame -> arm frame: x forward, y left, z up for the arm mounted as right arm
FILE_TO_ARM = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
# joint angles of the pose drawn in the STEP file, degrees.
# Zero has the camera on the inner side of the gripper (towards the robot); the file shows it at the back.
CAD_POSE_DEG = [0.0, 0.0, 0.0, 0.0, -90.0, 0.0]
LINKS = ['base_link', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6']

# sign: +1 if the plus direction turns about the measured axis direction, -1 if against it
# limits in degrees; effort in Nm and velocity in rad/s are provisional, see README of the package
JOINTS = [
    dict(name='j1', sign=+1, lower=-120, upper=10, effort=6.0, velocity=0.5),
    dict(name='j2', sign=-1, lower=0, upper=105, effort=30.0, velocity=0.5),
    dict(name='j3', sign=+1, lower=-30, upper=150, effort=6.0, velocity=0.5),
    dict(name='j4', sign=-1, lower=-118, upper=118, effort=6.0, velocity=0.5),     # A3: berührt bei -122/+123
    dict(name='j5', sign=-1, lower=-10, upper=200, effort=3.6, velocity=0.5),
    dict(name='j6', sign=+1, lower=-119, upper=100, effort=3.6, velocity=0.5),     # A3: berührt bei -124
]

GRIPPER_FULL_OPENING_MM = 85.0
GRIPPER_TIP_TRAVEL_MM = 10.5
MARGIN_MM = 1.0
VISUAL_MIN_VOLUME_MM3 = 400.0
VISUAL_TRIANGLES = {'base_link': 9000, 'link1': 12000, 'link2': 10000, 'link3': 12000,
                    'link4': 8000, 'link5': 8000, 'link6': 16000}

# collision bodies: (kind, name patterns of the parts they must contain, joint whose axis a cylinder follows)
COLLISION = {
    'base_link': [('cylinder', [r'RobStride02', r'J1_Lagerdeckel', r'J1_Radiallager'], 'j1'),
                  ('box', [r'J1_Motorhalter_Basis'], None)],
    'link1': [('cylinder', [r'RobStride02', r'J2_Getriebegehaeuse', r'J2_Sonnenrad', r'J2_Kugellager', r'J2_Axiallager'], 'j2'),
              ('box', [r'J2_Motorhalter'], None),
              ('cylinder', [r'J1_Abtriebsnabe'], 'j1')],
    'link2': [('cylinder', [r'RobStride02', r'J3_Lagergehaeuse', r'J3_Lagerdeckel', r'J3_Axiallager'], 'j3'),
              ('box', [r'J3_Motorhalter'], None),
              ('cylinder', [r'J2_Planet'], 'j2')],            # Träger und Räder des Getriebes drehen mit dem Oberarm
    'link3': [('cylinder', [r'J3_Abtriebsnabe'], 'j3'),
              ('box', [r'Oberarmrohr'], None),
              ('box', [r'J4_Motorhalter'], None),
              ('cylinder', [r'RobStride02'], 'j4')],
    'link4': [('box', [r'J5_Motorhalter'], None),
              ('cylinder', [r'RobStride00'], 'j5')],
    'link5': [('box', [r'J6_Motorhalter'], None),
              ('cylinder', [r'RobStride00'], 'j6')],
    'link6': [('box', [r'Komponente155', r'Komponente67', r'Gehaeuse_Aussenkoerper'], None),
              ('box', [r'Grundkoerper', r'Mutter', r'Komponente69'], None),
              ('fingers', [r'Finger_', r'Greifpad', r'Lenker_', r'Koppel_'], None),
              ('box', [r'Orbbec', r'Komponente68'], None)],
}


def rot(axis, angle):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * (k @ k)


def rpy_of(r):
    """Roll, pitch, yaw of a rotation matrix, URDF convention R = Rz(yaw) Ry(pitch) Rx(roll)."""
    pitch = math.atan2(-r[2, 0], math.hypot(r[0, 0], r[1, 0]))
    if abs(math.cos(pitch)) < 1e-9:
        return 0.0, pitch, math.atan2(-r[0, 1], r[1, 1])
    return math.atan2(r[2, 1], r[2, 2]), pitch, math.atan2(r[1, 0], r[0, 0])


def fmt(values, digits=6):
    out = []
    for v in values:
        v = round(float(v), digits)
        out.append('0' if v == 0 else f'{v:.{digits}f}'.rstrip('0').rstrip('.'))
    return ' '.join(out)


def weld(verts, tris, tol=1e-3):
    keys = np.round(verts / tol).astype(np.int64)
    _, first, inverse = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    tris = inverse.reshape(-1)[tris]
    good = (tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 0] != tris[:, 2])
    return verts[first], tris[good]


def write_stl(path, verts, tris):
    a, b, c = verts[tris[:, 0]], verts[tris[:, 1]], verts[tris[:, 2]]
    n = np.cross(b - a, c - a)
    length = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, length, out=np.zeros_like(n), where=length > 0)
    rec = np.zeros(len(tris), dtype=[('n', '<f4', 3), ('a', '<f4', 3), ('b', '<f4', 3), ('c', '<f4', 3), ('attr', '<u2')])
    rec['n'], rec['a'], rec['b'], rec['c'] = n, a, b, c
    with open(path, 'wb') as f:
        f.write(b'roboterarm-robstride visual mesh'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        f.write(rec.tobytes())


def cad_frames(ref):
    """Joint axes (by joint name), link origins and link rotations (by link name) in the arm frame, mm,
    for the pose drawn in the STEP file. Also used by grenzen_pruefen.py."""
    jm = ref['joints']
    # joint axes and link origins in the arm frame, pose as drawn
    axis_cad, origin_cad = {}, {'base_link': np.zeros(3)}
    stop_z = {'j1': 0.0, 'j3': jm['j3']['motor_bbox'][0][2], 'j5': jm['j5']['motor_bbox'][0][2]}
    for j, child in zip(JOINTS, LINKS[1:]):
        m = jm[j['name']]
        d = np.array(m['direction'])
        p = np.array(m['point'])
        k = int(np.argmax(np.abs(d)))
        # a point on the axis: where a lengthwise axis leaves its motor, the arm centre for a cross axis
        p = p + d * ((stop_z[j['name']] if k == 2 else 0.0) - p[k]) / d[k]
        axis_cad[j['name']] = FILE_TO_ARM @ d * j['sign']
        origin_cad[child] = FILE_TO_ARM @ p

    # rotation of every link frame in the drawn pose; all frames are parallel to the arm frame at zero
    r_cad = {'base_link': np.eye(3)}
    for j, parent, child, q in zip(JOINTS, LINKS[:-1], LINKS[1:], CAD_POSE_DEG):
        r_cad[child] = rot(axis_cad[j['name']], math.radians(q)) @ r_cad[parent]
    return axis_cad, origin_cad, r_cad


def main():
    import fast_simplification

    src, pkg = sys.argv[1], sys.argv[2]
    ref = json.load(open(src + '/cad_reference.json', encoding='utf-8'))
    jm = ref['joints']
    axis_cad, origin_cad, r_cad = cad_frames(ref)

    def to_link(link, pts_file):
        return (np.atleast_2d(pts_file) @ FILE_TO_ARM.T - origin_cad[link]) @ r_cad[link]

    def dir_link(link, d_file):
        return r_cad[link].T @ (FILE_TO_ARM @ np.asarray(d_file, float))

    joints = []
    for j, parent, child in zip(JOINTS, LINKS[:-1], LINKS[1:]):
        xyz = r_cad[parent].T @ (origin_cad[child] - origin_cad[parent])
        axis = r_cad[parent].T @ axis_cad[j['name']]
        joints.append(dict(j, parent=parent, child=child, xyz=xyz / 1000, axis=np.round(axis, 6)))

    # frames on the last link
    g = ref['gripper']
    cam = ref['camera']
    approach = dir_link('link6', [0, 0, -1])
    cam_side = dir_link('link6', np.sign(cam['housing_center'][1]) * np.array([0, 1, 0]))
    r_tool = np.column_stack([cam_side, np.cross(approach, cam_side), approach])
    grasp = to_link('link6', g['grasp_point'])[0]
    tip = to_link('link6', [g['grasp_point'][0], g['grasp_point'][1], g['tip_z']])[0]
    view = dir_link('link6', cam['view_direction'])
    up = cam_side - view * float(cam_side @ view)
    up /= np.linalg.norm(up)
    r_cam = np.column_stack([view, np.cross(up, view), up])
    frames = [('grasp_point', grasp / 1000, rpy_of(r_tool)),
              ('finger_tip', tip / 1000, rpy_of(r_tool)),
              ('camera_nominal', to_link('link6', cam['glass_center'])[0] / 1000, rpy_of(r_cam))]

    # geometry per link
    jaw = np.abs(dir_link('link6', g['jaw_axis']))
    visual, collision, report = {}, {}, []
    shutil.rmtree(pkg + '/meshes/visual', ignore_errors=True)
    os.makedirs(pkg + '/meshes/visual', exist_ok=True)
    os.makedirs(pkg + '/urdf', exist_ok=True)
    os.makedirs(pkg + '/config', exist_ok=True)
    for i, link in enumerate(LINKS):
        data = np.load(f'{src}/link_{i}.npz')
        names = [str(n) for n in data['names']]
        counts = data['counts']
        vo = np.concatenate([[0], np.cumsum(counts[:, 0])])
        to = np.concatenate([[0], np.cumsum(counts[:, 1])])
        verts = to_link(link, data['V'].astype(float))
        tris = data['T']

        # visual mesh: drop screws and balls, weld, simplify
        vv, tt, off = [], [], 0
        for k, name in enumerate(names):
            if data['vol'][k] < VISUAL_MIN_VOLUME_MM3:
                continue
            vv.append(verts[vo[k]:vo[k + 1]])
            tt.append(tris[to[k]:to[k + 1]] + off)
            off += counts[k, 0]
        v, t = weld(np.vstack(vv), np.vstack(tt))
        target = VISUAL_TRIANGLES[link]
        if len(t) > target:
            v, t = fast_simplification.simplify(v.astype(np.float32), t.astype(np.int32),
                                                target_reduction=1.0 - target / len(t))
        write_stl(f'{pkg}/meshes/visual/{link}.stl', np.asarray(v, float) / 1000, np.asarray(t))
        visual[link] = len(t)

        # collision bodies
        bodies, covered = [], np.zeros(len(verts), bool)
        for kind, patterns, joint in COLLISION[link]:
            pick = np.zeros(len(verts), bool)
            for k, name in enumerate(names):
                if any(re.search(p, name.split(' / ')[0]) or re.search(p, name.split(' / ')[-1])
                       or re.search(p, name) for p in patterns):
                    pick[vo[k]:vo[k + 1]] = True
            assert pick.any(), (link, patterns)
            pts = verts[pick]
            lo, hi = pts.min(0) - MARGIN_MM, pts.max(0) + MARGIN_MM
            if kind == 'fingers':
                grow = (GRIPPER_FULL_OPENING_MM - g['pad_gap']) / 2
                lo, hi = lo - jaw * grow, hi + jaw * grow
                lo = lo + np.minimum(approach, 0) * GRIPPER_TIP_TRAVEL_MM
                hi = hi + np.maximum(approach, 0) * GRIPPER_TIP_TRAVEL_MM
            if kind == 'cylinder':
                m = jm[joint]
                d = dir_link(link, m['direction'])
                k = int(np.argmax(np.abs(d)))
                p0 = to_link(link, m['point'])[0]
                radial = np.delete(pts - p0, k, axis=1)
                radius = float(np.linalg.norm(radial, axis=1).max()) + MARGIN_MM
                center = p0.copy()
                center[k] = (lo[k] + hi[k]) / 2
                length = hi[k] - lo[k]
                rpy = {0: (0, math.pi / 2, 0), 1: (math.pi / 2, 0, 0), 2: (0, 0, 0)}[k]
                bodies.append(dict(kind='cylinder', xyz=center / 1000, rpy=rpy, radius=radius / 1000, length=length / 1000))
                inside = (np.linalg.norm(np.delete(verts - p0, k, axis=1), axis=1) <= radius) & \
                         (verts[:, k] >= lo[k]) & (verts[:, k] <= hi[k])
            else:
                bodies.append(dict(kind='box', xyz=(lo + hi) / 2000, rpy=(0, 0, 0), size=(hi - lo) / 1000))
                inside = np.all((verts >= lo) & (verts <= hi), axis=1)
            covered |= inside
        collision[link] = bodies
        open_parts = sorted({names[k].split(' / ')[-1] for k in range(len(names)) if not covered[vo[k]:vo[k + 1]].all()})
        report.append((link, len(names), visual[link], len(bodies), int((~covered).sum()), open_parts[:6]))

    # xacro
    L = []
    w = L.append
    w('<?xml version="1.0"?>')
    w('<!--')
    w('  Sechsachsiger Arm mit RobStride-Motoren, Greifer 85 mm und Handkamera.')
    w(f'  Erzeugt mit tools/cad/build_model.py aus hardware/cad/{ref["source"]}. Nicht von Hand ändern.')
    w('  Namen, Nullstellung, Drehrichtungen und Grenzen: contracts/gelenke.md.')
    w('  Kraft- und Geschwindigkeitsgrenzen sind vorläufig, siehe README des Pakets.')
    w('-->')
    w('<robot xmlns:xacro="http://www.ros.org/wiki/xacro">')
    w('  <xacro:macro name="roboterarm" params="prefix:=arm_">')
    w('    <material name="${prefix}aluminium"><color rgba="0.72 0.74 0.77 1"/></material>')
    w('    <material name="${prefix}greifer"><color rgba="0.25 0.27 0.30 1"/></material>')
    for link in LINKS:
        w('')
        w(f'    <link name="${{prefix}}{link}">')
        w('      <visual>')
        w(f'        <geometry><mesh filename="package://roboterarm_description/meshes/visual/{link}.stl"/></geometry>')
        w(f'        <material name="${{prefix}}{"greifer" if link == "link6" else "aluminium"}"/>')
        w('      </visual>')
        for b in collision[link]:
            w('      <collision>')
            w(f'        <origin xyz="{fmt(b["xyz"])}" rpy="{fmt(b["rpy"])}"/>')
            if b['kind'] == 'box':
                w(f'        <geometry><box size="{fmt(b["size"])}"/></geometry>')
            else:
                w(f'        <geometry><cylinder radius="{fmt([b["radius"]])}" length="{fmt([b["length"]])}"/></geometry>')
            w('      </collision>')
        w('    </link>')
    for j in joints:
        w('')
        w(f'    <joint name="${{prefix}}{j["name"]}" type="revolute">')
        w(f'      <origin xyz="{fmt(j["xyz"])}" rpy="0 0 0"/>')
        w(f'      <parent link="${{prefix}}{j["parent"]}"/>')
        w(f'      <child link="${{prefix}}{j["child"]}"/>')
        w(f'      <axis xyz="{fmt(j["axis"])}"/>')
        w(f'      <limit lower="{fmt([math.radians(j["lower"])])}" upper="{fmt([math.radians(j["upper"])])}" '
          f'effort="{fmt([j["effort"]])}" velocity="{fmt([j["velocity"]])}"/>')
        w('    </joint>')
    for name, xyz, rpy in frames:
        w('')
        w(f'    <link name="${{prefix}}{name}"/>')
        w(f'    <joint name="${{prefix}}{name}_fixed" type="fixed">')
        w(f'      <origin xyz="{fmt(xyz)}" rpy="{fmt(rpy)}"/>')
        w('      <parent link="${prefix}link6"/>')
        w(f'      <child link="${{prefix}}{name}"/>')
        w('    </joint>')
    w('  </xacro:macro>')
    w('</robot>')
    open(pkg + '/urdf/roboterarm.xacro', 'w', encoding='utf-8').write('\n'.join(L) + '\n')

    ref['model'] = dict(file_to_arm=FILE_TO_ARM.tolist(), cad_pose_deg=CAD_POSE_DEG,
                        gripper_full_opening=GRIPPER_FULL_OPENING_MM, margin=MARGIN_MM)
    json.dump(ref, open(pkg + '/config/cad_reference.json', 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
    for row in report:
        print('%-10s parts %3d  triangles %6d  bodies %d  vertices outside %d %s' % row)
    for j in joints:
        print(j['name'], fmt(j['xyz'] * 1000, 2), 'axis', fmt(j['axis'], 3))
    for name, xyz, rpy in frames:
        print(name, fmt(np.array(xyz) * 1000, 2), 'rpy', fmt(np.degrees(rpy), 2))


if __name__ == '__main__':
    main()
