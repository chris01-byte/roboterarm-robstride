"""Das Netz des Greifers mit ganz offenen Fingern. Ohne ROS.

Die STEP-Datei zeigt ihn halb offen, mit 42,5 mm zwischen den Backen, außen 98 mm breit. Zugreifen, umsehen und fahren tut er
mit bis zu 85 mm, dann ist er außen 141 mm breit. Neben dem Gegenstand entscheidet das, ob ein Finger etwas anderes berührt.

Die Finger sind an Parallellenkern geführt: Sie rücken nach außen und ein Stück zum Handgelenk hin, ohne sich zu drehen, die
Lenker drehen sich um ihre Gelenke am Gehäuse. Die Maße stammen aus kinematik.py in roboterarm_greifer, ein Test dort
vergleicht sie.
"""
import math

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

HINAUS, ZURUECK = 0.02125, 0.00966      # m, so weit rückt jeder Finger von halb nach ganz offen
DREHUNG = math.radians(28.09)           # so weit dreht sich jeder Lenker
GELENKE = (0.0205, -0.1111), (0.0343, -0.1077)      # m, (|x|, z) der Lenker am Gehäuse, innen und außen, im Rahmen des Glieds 6
FINGER_AB, LENKER_AB, LENKER_DICK = -0.140, -0.150, 0.0045      # m: daran sind Finger und Lenker im Netz zu erkennen


def offen(dreiecke):
    """Dieselben Dreiecke (n, 3, 3), m, mit den Fingern 85 mm offen."""
    aus = np.array(dreiecke, float)
    teil = _teile(aus)
    for k in range(teil.max() + 1):
        hier = teil == k
        ecken = aus[hier]
        lo, hi = ecken.min(axis=(0, 1)), ecken.max(axis=(0, 1))
        seite = 1.0 if lo[0] + hi[0] > 0 else -1.0
        if hi[2] < FINGER_AB:
            aus[hier] = ecken + [seite * HINAUS, 0.0, ZURUECK]
        elif lo[2] < LENKER_AB and max(-lo[1], hi[1]) < LENKER_DICK:
            innen = min(abs(lo[0]), abs(hi[0])) < 0.015         # der innere Lenker trägt den Hebel und reicht fast zur Mitte
            gx, gz = GELENKE[0 if innen else 1]
            x, z = seite * ecken[..., 0] - gx, ecken[..., 2] - gz
            c, s = math.cos(DREHUNG), math.sin(DREHUNG)
            aus[hier] = np.stack([seite * (gx + c * x - s * z), ecken[..., 1], gz + s * x + c * z], axis=-1)
    return aus


def _teile(dreiecke):
    """Zu welchem zusammenhängenden Teil des Netzes jedes Dreieck gehört."""
    ecken, nummer = np.unique(np.round(dreiecke.reshape(-1, 3), 6), axis=0, return_inverse=True)
    f = nummer.reshape(-1, 3)
    kanten = np.vstack([f[:, :2], f[:, 1:]])
    netz = coo_matrix((np.ones(len(kanten)), (kanten[:, 0], kanten[:, 1])), shape=(len(ecken), len(ecken)))
    return connected_components(netz, directed=False)[1][f[:, 0]]
