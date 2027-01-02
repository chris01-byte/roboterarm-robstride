"""Synthetic scenes for the Nachmessen: table, robot body, objects, camera and gripper. No ROS dependency."""
import math
from pathlib import Path

import numpy as np
import yaml

from . import tiefe, umgebung


def share(package):
    local = Path(__file__).resolve().parents[2] / package
    if local.exists():
        return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(package))


def config(path=None):
    path = path or share('roboterarm_nachmessen') / 'config' / 'nachmessen.yaml'
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


class World:
    """Arm model, gripper mesh, scene and depth camera, loaded once."""

    def __init__(self, cfg=None, hub=0.0):
        from roboterarm_kalibrierung import aufbau
        from roboterarm_planning import greifer_offen, szene
        from roboterarm_planning.pruefung import ArmGeometry, stl_triangles
        self.cfg = cfg or config()
        xml = aufbau.urdf()
        from roboterarm_kalibrierung.modell import Arm
        self.arm = Arm(xml)
        self.geometry = ArmGeometry(xml, share('roboterarm_description') / 'meshes' / 'visual')
        # fully open, as it is whenever the arm looks for something to grasp
        self.gripper_mesh = greifer_offen.offen(stl_triangles(share('roboterarm_description') / 'meshes' / 'visual' / 'link6.stl'))
        self.scene = szene.load(hub=hub)
        self.camera = tiefe.from_config(self.cfg)
        self._layers = {}
        # What the simulated camera sees but nobody tells the planning: see umgebung.py
        fremd = umgebung.vorhanden()
        self.fixed = [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in umgebung.ohne_eigenen_tisch(self.scene, fremd)] + fremd
        self._am_anfang, self._fremd = self.fixed, len(fremd)

    def umgebung_setzen(self, vor, hoch):
        """The surface and everything around it now stand this much further away and higher than at the start (umgebung.THEMA)."""
        ab = len(self._am_anfang) - self._fremd
        self.fixed = [umgebung.verschoben(b, vor, hoch) if i >= ab or b.name == 'tisch' else b for i, b in enumerate(self._am_anfang)]

    def objects(self, placements):
        """placements: (kind, name, x, y, yaw[, bottom z]) -> bodies, standing on the table unless z is given.

        A lifted object is drawn upright at its height. Tilted objects are not drawn tilted.
        """
        return [tiefe.make_object(p[0], self.cfg['gegenstaende'][p[0]], p[1], p[2], p[3],
                                  p[5] if len(p) > 5 else self.scene.table_top_z, p[4])
                for p in placements]

    def gripper_triangles(self, link6_pose):
        return self.gripper_mesh @ link6_pose[:3, :3].T + link6_pose[:3, 3]

    def gripper_filter(self, link6_pose, margin=0.005):
        """Function telling which points lie on the gripper (inside its collision bodies plus margin)."""
        bodies = self.geometry.bodies.get('arm_link6', [])
        inv = np.linalg.inv(link6_pose)

        def inside(points):
            local = points @ inv[:3, :3].T + inv[:3, 3]
            hit = np.zeros(len(points), bool)
            for r, t, (kind, dim) in bodies:
                p = (local - t) @ r
                if kind == 'box':
                    hit |= np.all(np.abs(p) <= dim / 2 + margin, axis=1)
                else:
                    hit |= (np.hypot(p[:, 0], p[:, 1]) <= dim[0] + margin) & (np.abs(p[:, 2]) <= dim[1] / 2 + margin)
            return hit
        return inside

    def look_at(self, target, distance, down_deg, side_deg):
        """Camera pose looking at target from distance, down_deg below the horizontal.

        side_deg: direction from the target to the camera, 180 = from the robot's side (camera at smaller x).
        The image x axis stays horizontal.
        """
        e, a = math.radians(down_deg), math.radians(side_deg)
        back = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
        z = -back
        x = np.cross(z, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        m = np.eye(4)
        m[:3, :3] = np.column_stack([x, y, z])
        m[:3, 3] = np.asarray(target, float) + distance * back
        return m

    def gripper_depth(self, seat=None):
        """Depth image of the gripper alone. It never moves in front of the camera, so it is drawn once."""
        seat = self.arm.camera_nominal if seat is None else seat
        key = (self.camera, seat.tobytes())
        if key not in self._layers:
            self._layers[key] = tiefe.gripper_layer(self.camera, seat, self.gripper_mesh)
        return self._layers[key]

    def trim(self, depth, camera_pose):
        """A depth image of the camera with the rims that belong to nothing marked as negative. Every image the arm uses goes through here first."""
        return tiefe.trim(self.camera, depth, self.cfg['messen']['saum'] if self.camera.smear > 0 else 0.0, camera_pose)

    def picture(self, camera_pose, bodies, rng, seat=None, noise=True, steady=None):
        """Depth image as the camera sends it."""
        return tiefe.render(self.camera, camera_pose, self.fixed + bodies, rng=rng, noise=noise,
                            gripper=self.gripper_depth(self.arm.camera_nominal if seat is None else seat), steady=steady)

    def view(self, camera_pose, bodies, rng, seat=None, noise=True, steady=None):
        """The same, and the points in the arm frame, as the calibrated arm would compute them: (image, points, pose of arm_link6)."""
        link6 = camera_pose @ np.linalg.inv(self.arm.camera_nominal if seat is None else seat)
        depth = self.picture(camera_pose, bodies, rng, seat, noise, steady)
        pts = self.camera.points(self.trim(depth, camera_pose) if noise else depth)
        world = pts @ camera_pose[:3, :3].T + camera_pose[:3, 3]
        return depth, world, link6
