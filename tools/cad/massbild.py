#!/usr/bin/env python3
"""Zeichnet das Maßbild des Arms, von vorn und von rechts, in der Stellung der STEP-Datei.

Alle Maße kommen aus config/cad_reference.json, die Form aus den Netzen des Modells. Nichts ist von Hand eingetragen.

usage: python massbild.py <package_dir> <out.png>
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import PolyCollection
from matplotlib.patches import Patch

PKG = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(PKG / 'test'))
import test_model as tm  # noqa: E402

COLORS = ['#8a949c', '#2a78d6', '#0d7c8c', '#eb6834', '#7a5cc7', '#2e9e5b', '#c0407a']
NAMES = ['Fuß mit J1-Motor', 'nach J1', 'nach J2', 'Oberarm (nach J3)', 'nach J4', 'nach J5', 'Greifer mit Kamera']
AXES = [('j1', 'J1  Schulter drehen'), ('j2', 'J2  Arm heben, mit 5:1-Getriebe'), ('j3', 'J3  Oberarm drehen'), ('j4', 'J4  Ellenbogen'),
        ('j5', 'J5  Unterarm drehen'), ('j6', 'J6  Handgelenk')]
INK, MUTED = '#131a1f', '#5d6a74'
LIGHT = np.array([0.35, -0.45, 0.82]) / np.linalg.norm([0.35, -0.45, 0.82])


def draw(ax, meshes, right, depth, sign):
    """Alle Glieder in einer Ansicht, das Fernste zuerst. right: Achse nach rechts im Bild, depth: Blickachse."""
    polys, cols, depths = [], [], []
    for tri, color in zip(meshes, COLORS):
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        rgb = np.array([int(color[i:i + 2], 16) for i in (1, 3, 5)]) / 255
        polys.append(tri[:, :, [right, 2]])
        cols.append(rgb[None, :] * (0.62 + 0.38 * np.clip(n @ LIGHT, 0, 1))[:, None])
        depths.append(sign * tri[:, :, depth].mean(1))
    order = np.argsort(np.concatenate(depths))
    ax.add_collection(PolyCollection(np.vstack(polys)[order], facecolors=np.vstack(cols)[order], edgecolors='none',
                                     antialiaseds=False, rasterized=True))


def main():
    cad = json.loads((PKG / 'config' / 'cad_reference.json').read_text(encoding='utf-8'))
    pose = tm.Model().fk(tm.rad(cad['model']['cad_pose_deg']))
    meshes = []
    for link in tm.LINKS:
        t = pose[tm.PREFIX + link]
        meshes.append((tm.stl_points(link).reshape(-1, 3, 3) @ t[:3, :3].T + t[:3, 3]) * 1000)
    z = {n: cad['joints'][n]['point'][2] for n in ('j2', 'j4', 'j6')}
    grasp = cad['gripper']['grasp_point'][2]
    motor = {n: 0.5 * sum(cad['joints'][n]['motor_bbox'][k][2] for k in (0, 1)) for n in ('j1', 'j3', 'j5')}

    fig, (front, side) = plt.subplots(1, 2, figsize=(11.2, 11.4), dpi=165)
    draw(front, meshes, right=1, depth=0, sign=+1)
    draw(side, meshes, right=0, depth=1, sign=-1)
    for ax, title, left, right in ((front, 'Von vorn', 'außen', 'Robotermitte'), (side, 'Von rechts, Kamera sitzt hinten am Greifer', 'hinten', 'vorn')):
        ax.set_aspect('equal')
        ax.set_xlim(-120, 330)
        ax.set_ylim(-760, 105)
        ax.axis('off')
        ax.text(-112, 92, title, fontsize=13, fontweight='bold', color=INK, va='top')
        ax.text(-112, -738, left, fontsize=10, color=MUTED)
        ax.text(112, -738, right, fontsize=10, color=MUTED, ha='right')
    dash = dict(color=INK, lw=1.2, ls=(0, (9, 2.5, 1.5, 2.5)))
    for name, label in AXES:
        if name in z:
            front.plot([-88, 105], [z[name]] * 2, **dash)
        else:
            front.plot([0, 0], [motor[name] - 42, motor[name] + 42], **dash)
            side.plot([0, 0], [motor[name] - 42, motor[name] + 42], **dash)
        front.text(112, z.get(name, motor.get(name)), label, fontsize=10.5, color=INK, va='center')
    front.plot([-72, 105], [grasp] * 2, color=INK, lw=1.1)
    front.text(112, grasp, 'Greifpunkt', fontsize=10.5, color=INK, va='center')
    marks = [(z['j2'], 'Achse J2'), (z['j4'], 'Achse J4'), (z['j6'], 'Achse J6'), (grasp, 'Greifpunkt')]
    for height, label in marks:
        side.plot([66, 136], [height] * 2, color=MUTED, lw=0.9)
        side.text(140, height, label, fontsize=10, color=MUTED, va='center')
        if label != 'Greifpunkt':
            side.plot([0], [height], 'o', ms=10, mfc='white', mec=INK, mew=1.3)
            side.plot([0], [height], '+', ms=10, mec=INK, mew=1.1)
    for (a, _), (b, _) in zip(marks[:-1], marks[1:]):
        side.annotate('', (122, a), (122, b), arrowprops=dict(arrowstyle='<->', color=INK, lw=1.3, shrinkA=0, shrinkB=0))
        side.text(130, 0.5 * (a + b), f'{a - b:.1f} mm'.replace('.', ','), fontsize=12, fontweight='bold', color=INK, va='center')
    side.text(-112, cad['camera']['glass_center'][2] + 42, 'Gemini 305', fontsize=10, color=INK)
    fig.legend(handles=[Patch(color=c, label=n) for c, n in zip(COLORS, NAMES)], loc='lower center', ncol=4, frameon=False, fontsize=10)
    fig.subplots_adjust(left=0.01, right=0.995, top=0.995, bottom=0.06, wspace=0.0)
    fig.savefig(sys.argv[2], facecolor='white')


if __name__ == '__main__':
    main()
