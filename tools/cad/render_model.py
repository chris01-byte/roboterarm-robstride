#!/usr/bin/env python3
"""Draw the arm model in several poses, from the front and from the right.

Reads the description package the same way the tests do (xacro, own forward
kinematics, STL meshes) and draws meshes, collision bodies, grasp point and
the nominal view direction of the camera.

usage: python render_model.py <package_dir> <out.png>
"""
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection, PolyCollection

PKG = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(PKG / 'test'))
import test_model as tm  # noqa: E402

COLORS = ['#8a949c', '#2a78d6', '#0d7c8c', '#eb6834', '#7a5cc7', '#2e9e5b', '#c0407a']
INK, MUTED, BODY = '#131a1f', '#5d6a74', '#131a1f'
POSES = [('Null und Ruhe', [0, 0, 0, 0, 0, 0], 'stromlos, Kamera innen'),
         ('Kamera vorn', [0, 0, 0, 50, 90, 0], 'J4 = 50°, J5 = +90°'),
         ('Wie gezeichnet', [0, 0, 0, 0, -90, 0], 'J5 = −90°, Kamera hinten'),
         ('Bereit', [0, 35, 0, 90, 90, -20], '0 / 35 / 0 / 90 / 90 / −20')]
# view: (title, screen-right axis, depth axis with sign, left label, right label)
VIEWS = [('von vorn', 1, (0, +1), 'außen', 'Robotermitte'),
         ('von rechts', 0, (1, -1), 'hinten', 'vorn')]
LIGHT = np.array([0.35, -0.45, 0.82])


def hex2rgb(h):
    return np.array([int(h[i:i + 2], 16) for i in (1, 3, 5)]) / 255


def body_edges(body, n=40):
    kind, t, dim = body
    if kind == 'box':
        c = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * np.array(dim) / 2
        pairs = [(a, b) for a in range(8) for b in range(a + 1, 8) if np.sum(c[a] != c[b]) == 1]
        seg = np.array([[c[a], c[b]] for a, b in pairs])
    else:
        r, length = dim
        ang = np.linspace(0, 2 * math.pi, n + 1)
        ring = np.column_stack([r * np.cos(ang), r * np.sin(ang), np.zeros(n + 1)])
        seg = []
        for z in (-length / 2, length / 2):
            p = ring + [0, 0, z]
            seg += [[p[i], p[i + 1]] for i in range(n)]
        for i in range(0, n, n // 8):
            seg.append([ring[i] + [0, 0, -length / 2], ring[i] + [0, 0, length / 2]])
        seg = np.array(seg)
    return seg @ t[:3, :3].T + t[:3, 3]


def main():
    model = tm.Model()
    meshes = {l: tm.stl_points(l).reshape(-1, 3, 3) for l in tm.LINKS}
    fig, axes = plt.subplots(2, len(POSES), figsize=(13.2, 10.6), dpi=170)
    for col, (title, pose_deg, note) in enumerate(POSES):
        pose = model.fk(tm.rad(pose_deg))
        for row, (vname, right, (depth, dsign), left_label, right_label) in enumerate(VIEWS):
            ax = axes[row, col]
            polys, cols, depths, lines = [], [], [], []
            for i, link in enumerate(tm.LINKS):
                t = pose[tm.PREFIX + link]
                tri = meshes[link] @ t[:3, :3].T + t[:3, 3]
                n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
                shade = 0.55 + 0.45 * np.clip(n @ LIGHT / np.linalg.norm(LIGHT), 0, 1)
                polys.append(tri[:, :, [right, 2]] * 1000)
                cols.append(np.clip(hex2rgb(COLORS[i])[None, :] * shade[:, None], 0, 1))
                depths.append(tri[:, :, depth].mean(1) * dsign)
                for body in model.bodies(link):
                    e = body_edges(body) @ t[:3, :3].T + t[:3, 3]
                    lines.append(e[:, :, [right, 2]] * 1000)
            polys, cols, depths = np.vstack(polys), np.vstack(cols), np.concatenate(depths)
            order = np.argsort(depths)
            ax.add_collection(PolyCollection(polys[order], facecolors=cols[order], edgecolors='none',
                                             antialiaseds=False, rasterized=True))
            ax.add_collection(LineCollection(np.vstack(lines), colors=BODY, linewidths=0.45, alpha=0.55))
            g = pose[tm.PREFIX + 'grasp_point']
            c = pose[tm.PREFIX + 'camera_nominal']
            ray = np.array([c[:3, 3], c[:3, 3] + 0.16 * c[:3, 0]]) * 1000
            ax.plot(ray[:, right], ray[:, 2], color=INK, lw=0.9, dashes=(4, 2))
            ax.plot([g[right, 3] * 1000], [g[2, 3] * 1000], 'o', ms=5, mfc='white', mec=INK, mew=1.2)
            ax.set_aspect('equal')
            ax.set_xlim(-190, 520)
            ax.set_ylim(-790, 210)
            ax.axis('off')
            ax.text(-185, -775, left_label, fontsize=8.5, color=MUTED, ha='left')
            ax.text(515, -775, right_label, fontsize=8.5, color=MUTED, ha='right')
            if row == 0:
                ax.text(-185, 205, title, fontsize=12, color=INK, fontweight='bold', ha='left', va='top')
                ax.text(-185, 157, note, fontsize=9, color=MUTED, ha='left', va='top')
            ax.text(515, 205 if row == 0 else 120, vname, fontsize=9, color=MUTED, ha='right', va='top')
    fig.text(0.5, 0.012, 'Farbige Flächen: Glieder aus der STEP-Datei.  Dünne Linien: Kollisionskörper, am Greifer für die volle Öffnung von 85 mm.  '
             'Kreis: Greifpunkt.  Strichlinie: Blickrichtung der Kamera.', fontsize=9, color=MUTED, ha='center')
    fig.subplots_adjust(left=0.01, right=0.99, top=0.985, bottom=0.04, wspace=0.02, hspace=0.02)
    fig.savefig(sys.argv[2], facecolor='white')


if __name__ == '__main__':
    main()
