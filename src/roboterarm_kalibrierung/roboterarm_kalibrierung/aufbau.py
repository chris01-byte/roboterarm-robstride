"""Everything a calibration run needs, loaded from the files of the packages. No ROS dependency."""
import dataclasses
from pathlib import Path

import numpy as np
import yaml

from . import brett, geo, kamera, modell


def share(package):
    local = Path(__file__).resolve().parents[2] / package
    if local.exists():
        return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(package))


def config(path=None):
    path = path or share('roboterarm_kalibrierung') / 'config' / 'kalibrierung.yaml'
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


def urdf():
    import xacro
    return xacro.process_file(str(share('roboterarm_description') / 'urdf' / 'roboterarm.urdf.xacro')).toxml()


class Setup:
    def __init__(self, cfg=None, hub=0.0):
        from roboterarm_planning import szene
        from roboterarm_planning.pruefung import ArmGeometry
        self.cfg = cfg or config()
        xml = urdf()
        self.arm = modell.Arm(xml)
        self.geometry = ArmGeometry(xml, share('roboterarm_description') / 'meshes' / 'visual')
        self.board = brett.from_config(self.cfg)
        self.camera = kamera.from_config(self.cfg)
        self.corners = self.board.corners()
        table_scene = szene.load(hub=hub)
        self.base_height = -table_scene.floor_z
        self.board_pose = brett.wall_pose(self.cfg, self.base_height)
        wall_x = self.board_pose[0, 3]
        wall = szene.Box('wand', (wall_x + 0.01, 0.0, 0.0), (0.02, 3.0, 4.0))
        kept = tuple(b for b in table_scene.obstacles if b.name != 'tisch')
        self.scene = dataclasses.replace(table_scene, obstacles=kept + (wall,))
        self.table_scene = table_scene

    def grasp_pairs(self, xs=(0.32, 0.41, 0.48), ys=(-0.20, -0.05, 0.10), height=0.058):
        """(q_view, q_grasp, point) for objects on the table: the camera looks from the pre-grasp."""
        from roboterarm_planning import griff
        from .lagen import SEEDS_DEG
        seeds = [np.radians(s) for s in SEEDS_DEG]
        out = []
        for x in xs:
            for y in ys:
                z = self.table_scene.table_top_z + height
                for g in griff.candidates((x, y), z)[:7]:
                    grasp = geo.transform(g.rotation, g.position)
                    q2 = self.arm.ik(grasp, frame='grasp', seeds=seeds)
                    if q2 is None:
                        continue
                    q1 = self.arm.ik(geo.transform(g.rotation, g.pre), frame='grasp', seeds=[q2] + seeds)
                    if q1 is None:
                        continue
                    out.append((q1, q2, np.array(g.position)))
                    break
        return out
