#!/usr/bin/env python3
"""How well does the Nachmessen work? Random objects, reported spots and camera views.

For each trial: one object of each kind somewhere on the table, sometimes a
neighbour close by, the reported spot off by the OAK's error, the camera
looking at the spot from 0.18 to 0.32 m and 35 to 65 degrees down. Errors are
split into along the view (horizontal) and across it.

usage: python studie.py [trials] [scale_error] [seed] [ideal]
    ideal: a camera without smeared edges and grain, as it was assumed until 2026-12-31
"""
import math
import sys
from dataclasses import replace

import numpy as np

from roboterarm_nachmessen import kuenstlich, messen, tiefe

KINDS = ('dose', 'becher', 'schachtel')


def run(trials=60, scale=0.0, seed=0, oak_sigma=0.025, neighbour=0.3, log=print, ideal=False):
    world = kuenstlich.World()
    world.camera = replace(tiefe.ideal(world.camera) if ideal else world.camera, scale=scale)
    rng = np.random.default_rng(seed)
    sc = world.scene
    rows = {k: [] for k in KINDS}
    for trial in range(trials):
        kind = KINDS[trial % 3]
        x = sc.table_front_x + rng.uniform(0.08, 0.30)
        y = rng.uniform(-0.22, 0.12)
        yaw = rng.uniform(0, math.pi)
        placements = [(kind, 'ziel', x, y, yaw)]
        if rng.random() < neighbour:                          # a second object 9 to 14 cm away
            a = rng.uniform(0, 2 * math.pi)
            dist = rng.uniform(0.09, 0.14)
            placements.append((KINDS[rng.integers(3)], 'nachbar', x + dist * math.cos(a), y + dist * math.sin(a), 0.0))
        bodies = world.objects(placements)
        hint = np.array([x, y]) + rng.normal(0, oak_sigma, 2)
        target = np.array([hint[0], hint[1], sc.table_top_z + 0.06])
        distance, down, side = rng.uniform(0.18, 0.32), rng.uniform(35, 65), 180 + rng.uniform(-35, 35)
        cam = world.look_at(target, distance, down, side)
        depth, pts, link6 = world.view(cam, bodies, rng)
        r = messen.measure(pts, hint, kind, world.cfg, world.gripper_filter(link6), sc.table_top_z, view=(world.camera, cam, world.trim(depth, cam)))
        spec = world.cfg['gegenstaende'][kind]
        true_w = spec['durchmesser'] if 'durchmesser' in spec else min(spec['breite'], spec['tiefe'])
        if not r.ok:
            rows[kind].append(dict(ok=False, reason=r.reason, hint_err=float(np.linalg.norm(hint - [x, y]))))
            continue
        e = r.center[:2] - np.array([x, y])
        view = np.array([math.cos(math.radians(side)), math.sin(math.radians(side))])   # target to camera, horizontal
        if np.linalg.norm(e) > 0.005:
            log(f'  Ausreißer {kind}: {np.linalg.norm(e) * 1000:.1f} mm, Abstand {distance:.2f} m, {down:.0f} Grad abwärts, '
                f'Seite {side:.0f}, Nachbar {len(placements) > 1}, Breite {r.width * 1000:.1f}, Drehung {math.degrees(yaw):.0f}/{math.degrees(r.yaw):.0f}')
        rows[kind].append(dict(ok=True, along=float(e @ view), across=float(e @ np.array([-view[1], view[0]])),
                               err=float(np.linalg.norm(e)), width=r.width - true_w, height=r.height - spec['hoehe']))
    summary = {}
    for kind, rs in rows.items():
        good = [r for r in rs if r['ok']]
        bad = [r['reason'] for r in rs if not r['ok']]
        if not good:
            summary[kind] = dict(n=len(rs), ok=0, reasons=bad)
            continue
        err = np.array([r['err'] for r in good]) * 1000
        along = np.array([r['along'] for r in good]) * 1000
        across = np.array([r['across'] for r in good]) * 1000
        width = np.array([r['width'] for r in good]) * 1000
        height = np.array([r['height'] for r in good]) * 1000
        summary[kind] = dict(n=len(rs), ok=len(good), err_rms=float(np.sqrt(np.mean(err ** 2))), err_max=float(err.max()),
                             along_mean=float(along.mean()), across_mean=float(across.mean()),
                             width_mean=float(width.mean()), width_sd=float(width.std()),
                             height_mean=float(height.mean()), reasons=bad)
        s = summary[kind]
        log(f"{kind:9s} {s['ok']}/{s['n']} gemessen, Lage rms {s['err_rms']:.2f} mm, größter Fehler {s['err_max']:.2f} mm, "
            f"zur Kamera hin {s['along_mean']:+.2f} mm, quer {s['across_mean']:+.2f} mm, "
            f"Breite {s['width_mean']:+.1f}±{s['width_sd']:.1f} mm, Höhe {s['height_mean']:+.1f} mm"
            + (f", nicht gemessen: {bad}" if bad else ''))
    return summary


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if a != 'ideal']
    run(int(args[0]) if args else 60, float(args[1]) if len(args) > 1 else 0.0, int(args[2]) if len(args) > 2 else 0, ideal='ideal' in sys.argv)
