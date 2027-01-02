#!/usr/bin/env python3
"""Write the SRDF of the arm: planning group, named poses and the link pairs MoveIt does not need to check.

A pair is left out of the collision check when
  - the links are neighbours in the chain (they touch at the joint by design), or
  - their collision bodies never touch in SAMPLES random poses within the joint limits. Pairs in ALWAYS stay checked anyway.

Uses the collision bodies of the URDF and python-fcl. Same seed, same result.

usage: python srdf_erzeugen.py <description_package> <out.srdf>
"""
import math
import sys
from pathlib import Path

import fcl
import numpy as np

PKG = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(PKG / 'test'))
import test_model as tm  # noqa: E402

SAMPLES = 20000
SEED = 7
# The upper arm comes within 10 mm of the base at the limit of J2 and hits it 8.5 degrees further, see contracts/gelenke.md.
ALWAYS = {('base_link', 'link2')}
# named poses in degrees, J1..J6, see contracts/gelenke.md
POSES = {
    'ruhe': [0, 0, 0, 0, 0, 0],
    'kamera_vorn': [0, 0, 0, 50, 90, 0],
    'tragen': [0, 0, 0, 90, 90, 0],
    'bereit': [0, 35, 0, 90, 90, -20],
    'tragen_am_tisch': [-55, 88, 134, 107, 161, 41],
    'fahren': [0, 0, 5, 25, 90, 65],
}


def fcl_bodies(model, link):
    out = []
    for kind, t, dim in model.bodies(link):
        geom = fcl.Box(*dim) if kind == 'box' else fcl.Cylinder(dim[0], dim[1])
        out.append((geom, t))
    return out


def collide(a, ta, b, tb):
    for ga, la in a:
        wa = ta @ la
        oa = fcl.CollisionObject(ga, fcl.Transform(wa[:3, :3], wa[:3, 3]))
        for gb, lb in b:
            wb = tb @ lb
            ob = fcl.CollisionObject(gb, fcl.Transform(wb[:3, :3], wb[:3, 3]))
            if fcl.collide(oa, ob, fcl.CollisionRequest(), fcl.CollisionResult()):
                return True
    return False


def main():
    model = tm.Model()
    links = tm.LINKS
    bodies = {l: fcl_bodies(model, l) for l in links}
    rng = np.random.default_rng(SEED)
    lo = np.radians([tm.LIMITS_DEG[n][0] for n in tm.JOINTS])
    hi = np.radians([tm.LIMITS_DEG[n][1] for n in tm.JOINTS])
    pairs = [(a, b) for i, a in enumerate(links) for b in links[i + 1:]]
    adjacent = {(links[i], links[i + 1]) for i in range(len(links) - 1)}
    hits = dict.fromkeys(pairs, 0)
    for _ in range(SAMPLES):
        q = rng.uniform(lo, hi)
        pose = model.fk(dict(zip(tm.JOINTS, q)))
        for a, b in pairs:
            if (a, b) in adjacent:
                continue
            if collide(bodies[a], pose[tm.PREFIX + a], bodies[b], pose[tm.PREFIX + b]):
                hits[(a, b)] += 1
    disabled = []
    for a, b in pairs:
        if (a, b) in adjacent:
            disabled.append((a, b, 'Adjacent'))
        elif hits[(a, b)] == 0 and (a, b) not in ALWAYS:
            disabled.append((a, b, 'Never'))
        print(f'{a:10s} {b:10s} {"benachbart" if (a, b) in adjacent else hits[(a, b)]}')

    lines = ['<?xml version="1.0"?>',
             '<!--',
             '  Erzeugt mit tools/moveit/srdf_erzeugen.py aus den Kollisionskörpern von roboterarm_description.',
             f'  Prüfung der Paare: {SAMPLES} zufällige Stellungen innerhalb der Gelenkgrenzen, Startwert {SEED}.',
             '  Nicht von Hand ändern.',
             '-->',
             '<robot name="roboterarm">',
             '  <group name="arm">',
             '    <chain base_link="arm_base_link" tip_link="arm_grasp_point"/>',
             '  </group>']
    for name, q in POSES.items():
        lines.append(f'  <group_state name="{name}" group="arm">')
        for joint, v in zip(tm.JOINTS, q):
            lines.append(f'    <joint name="{tm.PREFIX}{joint}" value="{math.radians(v):.6f}"/>')
        lines.append('  </group_state>')
    for a, b, reason in disabled:
        lines.append(f'  <disable_collisions link1="{tm.PREFIX}{a}" link2="{tm.PREFIX}{b}" reason="{reason}"/>')
    lines.append('</robot>')
    Path(sys.argv[2]).write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(f'{len(disabled)} von {len(pairs)} Paaren ausgenommen')


if __name__ == '__main__':
    main()
