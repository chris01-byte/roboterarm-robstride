#!/usr/bin/env python3
"""Choose the calibration poses for the wall board and write them to config/lagen_wand.yaml.

The board placement comes from config/kalibrierung.yaml. The poses are
checked for reach, joint limits, image, body, wall and self contact.

usage: python lagen_erzeugen.py <out.yaml>
"""
import sys

from roboterarm_kalibrierung import aufbau, datei, lagen


def main():
    setup = aufbau.Setup()
    targets = lagen.camera_targets(setup.board_pose, setup.board, setup.camera)
    poses = lagen.feasible(setup.arm, targets, setup.geometry, setup.scene)
    n = setup.cfg['aufnahme']['lagen']
    chosen = lagen.order(lagen.select(poses, n), [0.0] * 6)
    w = setup.cfg['wandbrett']
    info = {'erzeugt_mit': 'tools/kalibrierung/lagen_erzeugen.py',
            'wandbrett': dict(w), 'fuss_ueber_boden': round(setup.base_height, 4),
            'gepruefte_ziele': len(targets), 'brauchbare_lagen': len(poses)}
    datei.write_poses(chosen, sys.argv[1], info)
    print(f'{len(targets)} Kameraziele, {len(poses)} brauchbar, {len(chosen)} ausgewählt nach {sys.argv[1]}')


if __name__ == '__main__':
    main()
