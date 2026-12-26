"""Der ganz offene Greifer der Kollisionsprüfung bewegt sich wie die Kinematik des Greifers. Ohne ROS."""
import math
from pathlib import Path

import numpy as np
import pytest

from roboterarm_greifer import kinematik as kin
from roboterarm_planning import greifer_offen
from roboterarm_planning.pruefung import stl_triangles

NETZ = Path(__file__).resolve().parents[2] / 'roboterarm_description' / 'meshes' / 'visual' / 'link6.stl'


def test_die_masse_sind_die_der_kinematik():
    assert greifer_offen.HINAUS == pytest.approx((kin.TRAVEL - kin.S_HALF) / 1000.0)
    assert greifer_offen.ZURUECK == pytest.approx(kin.pad_shift(kin.TRAVEL), abs=2e-5)
    assert greifer_offen.DREHUNG == pytest.approx(kin.theta(kin.TRAVEL) - kin.theta(kin.S_HALF), abs=2e-3)
    assert greifer_offen.GELENKE[0][0] == pytest.approx(kin.AI[0] / 1000.0)


def test_jeder_lenker_bleibt_an_seinem_finger():
    """Finger rücken gerade, Lenker drehen sich. Wo sie verbunden sind, müssen beide gleich weit kommen."""
    for gx, gz in greifer_offen.GELENKE:
        halb, ganz = (kin.theta(s) for s in (kin.S_HALF, kin.TRAVEL))
        vorher = np.array([gx + kin.L / 1000 * math.sin(halb), gz - kin.L / 1000 * math.cos(halb)])
        nachher = np.array([gx + kin.L / 1000 * math.sin(ganz), gz - kin.L / 1000 * math.cos(ganz)])
        assert nachher - vorher == pytest.approx([greifer_offen.HINAUS, greifer_offen.ZURUECK], abs=1e-4)


def test_zwischen_den_offenen_backen_sind_85_mm():
    halb = stl_triangles(NETZ)
    offen = greifer_offen.offen(halb)
    for netz, weit in ((halb, 0.0425), (offen, 0.085)):
        backen = netz.reshape(-1, 3)
        backen = backen[backen[:, 2] < -0.170]
        links, rechts = backen[backen[:, 0] < 0], backen[backen[:, 0] > 0]
        assert rechts[:, 0].min() - links[:, 0].max() == pytest.approx(weit, abs=0.001)
    unbewegt = np.all(halb == offen, axis=(1, 2))
    assert 0.3 < unbewegt.mean() < 0.95 and halb[unbewegt][..., 2].min() > -0.130          # Gehäuse, Servo und Kamera
