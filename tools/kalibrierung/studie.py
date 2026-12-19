#!/usr/bin/env python3
"""Where should the wall board hang, and how accurate does the calibration get?

For every board placement: find usable poses, choose 24, then draw 40
random truths with built-in errors, calibrate, and measure where the
fingers end up when the camera has seen an object on the table.

usage: python studie.py [--schnell] [abstand,hoehe,seitlich ...]
"""
import sys
import time

import numpy as np

from roboterarm_kalibrierung import aufbau, ausgleich, brett, kuenstlich, lagen


def evaluate(setup, n_poses=24, trials=40, seed=0, sigma_px=None):
    targets = lagen.camera_targets(setup.board_pose, setup.board, setup.camera)
    poses = lagen.feasible(setup.arm, targets, setup.geometry, setup.scene)
    chosen = lagen.select(poses, n_poses)
    if len(chosen) < 8:
        return dict(targets=len(targets), feasible=len(poses), chosen=len(chosen))
    pairs = setup.grasp_pairs()
    rng = np.random.default_rng(seed)
    across, along, off_err, rms = [], [], [], []
    for _ in range(trials):
        truth = kuenstlich.draw_truth(setup.arm, setup.board_pose, setup.cfg, rng)
        views = kuenstlich.observe(setup.arm, setup.camera, setup.corners, truth, [p.q for p in chosen], setup.cfg,
                                   rng, sigma_px)
        result = ausgleich.solve(setup.arm, setup.camera, setup.corners, views, setup.board_pose)
        a, b = kuenstlich.grasp_error(setup.arm, truth, result, pairs, result.offsets)
        across.append(a)
        along.append(b)
        off_err.append(np.degrees(result.offsets[1:5] - truth.offsets[1:5]))
        rms.append(result.rms_px)
    across, along = np.concatenate(across), np.concatenate(along)
    return dict(targets=len(targets), feasible=len(poses), chosen=len(chosen), pairs=len(pairs),
                across_rms=1000 * float(np.sqrt(np.mean(across ** 2))), across_p95=1000 * float(np.percentile(across, 95)),
                along_rms=1000 * float(np.sqrt(np.mean(along ** 2))),
                offsets_rms=np.sqrt(np.mean(np.square(off_err), axis=0)).round(3).tolist(),
                residual_px=float(np.mean(rms)), poses=chosen)


def main():
    quick = '--schnell' in sys.argv
    places = [a for a in sys.argv[1:] if not a.startswith('--')]
    places = [tuple(float(v) for v in p.split(',')) for p in places] or [(0.50, 1.00, 0.0)]
    for distance, height, side in places:
        cfg = aufbau.config()
        cfg['wandbrett'].update(vor_der_schulter=distance, ueber_boden=height, seitlich=side)
        setup = aufbau.Setup(cfg)
        t0 = time.time()
        r = evaluate(setup, trials=8 if quick else 40)
        head = f'Wand {distance:.2f} m vor der Schulter, Brettmitte {height:.2f} m hoch, seitlich {side:+.2f} m:'
        if 'across_rms' not in r:
            print(head, f"nur {r['feasible']} brauchbare Lagen von {r['targets']}", flush=True)
            continue
        print(head, f"{r['feasible']} brauchbare Lagen von {r['targets']}, Griff quer {r['across_rms']:.2f} mm "
              f"(95 % {r['across_p95']:.2f}), längs {r['along_rms']:.2f} mm, Nullpunkte J2-J5 {r['offsets_rms']} Grad, "
              f"Rest {r['residual_px']:.2f} px, {time.time() - t0:.0f} s", flush=True)


if __name__ == '__main__':
    main()
