"""Wo eine Stelle aus einem Auftrag vom Roboter aus liegt (contracts/auftrag.md). Für den Arm und für die Attrappe gleich."""
import math

import numpy as np
from rclpy.time import Time
from roboterarm_planning.flaeche import RAHMEN

FRIST_S = 3.0                   # so lange darf es dauern, bis TF den Rahmen kennt


class Unbekannt(Exception):
    """Damit kann der Arm nichts anfangen. Der Text sagt der Person, warum, oder ist leer."""


class Umrechner:
    def __init__(self, node):
        self.node, self._tf = node, None

    def im_roboter(self, punkt, warten):
        """Ein Punkt aus einem Auftrag (PointStamped) im Rahmen base_footprint: (x, y, z).

        warten(sekunden) dreht den Knoten so lange, damit TF ankommt, und hört auf einen Abbruch.
        """
        rahmen, p = punkt.header.frame_id, np.array([punkt.point.x, punkt.point.y, punkt.point.z])
        if not np.isfinite(p).all():
            raise Unbekannt
        if rahmen == RAHMEN:
            return tuple(p)
        if self._tf is None:
            from tf2_ros import Buffer, TransformListener
            puffer = Buffer()
            self._tf = puffer, TransformListener(puffer, self.node)
        ende = self._jetzt() + FRIST_S
        while rahmen and not self._tf[0].can_transform(RAHMEN, rahmen, Time()) and self._jetzt() < ende:
            warten(0.05)
        try:
            t = self._tf[0].lookup_transform(RAHMEN, rahmen, Time()).transform
        except Exception as grund:                              # noqa: BLE001  tf2 hat dafür ein halbes Dutzend Arten
            raise Unbekannt(f'Der Arm weiß nicht, wo der Rahmen „{rahmen}“ liegt.') from grund
        q = t.rotation
        return tuple(drehung(q.x, q.y, q.z, q.w) @ p + [t.translation.x, t.translation.y, t.translation.z])

    def _jetzt(self):
        return self.node.get_clock().now().nanoseconds * 1e-9


def drehung(x, y, z, w):
    """Drehmatrix aus einem Quaternion."""
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
