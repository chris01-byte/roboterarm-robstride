"""Ist der Arm frei (contracts/frei.md)? Am Armmodell mit Schwerkraft, mit Treiber und Wächter wie in test_halten.py. Ohne ROS."""
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from roboterarm_robstride import protocol as p
from roboterarm_robstride.waechter import AUS, GEREGELT, HAELT, PAUSE, PERSON, SENKT, UNKLAR, Waechter

sys.path.insert(0, str(Path(__file__).parent))
from test_halten import BEREIT, CFG, GEHOBEN, GRENZEN, SEITLICH, Anlage  # noqa: E402

RUHE, TRAGEN = (0,) * 6, (0, 0, 0, 90, 90, 0)
SCHNELL = 0.4                           # rad/s, so schnell fahren geplante Bahnen
GENAU = 1.2                             # Grad: So weit darf ein Gelenk neben dem Weg sein, solange der Arm noch frei heißt


class Meldung(Anlage):
    """Anlage, die in jedem Takt aufschreibt, was der Wächter der Platine meldet: (Zeit, warum nicht frei, Winkel)."""

    def __init__(self, pose=RUHE, last=0.0, freigeben=True):
        self.meldungen = []
        super().__init__(pose, last, freigeben)

    def laufen(self, sekunden):
        for _ in range(int(round(sekunden * 100))):
            super().laufen(0.01)
            if self.w is None:
                continue
            if self.n % 100 == 0:                                   # der Lauscher sieht zehnmal in der Sekunde nach
                for j, m in zip(CFG.joints, self.arm.motors):
                    self.w.gesehen[j.can_id] = self.arm.time, p.decode_feedback(m.feedback(), j.profile)
            self.meldungen.append((self.arm.time, self.w.nicht_frei(), np.degrees(self.arm.q)))

    def ansagen(self, *posen, ab=0):
        self.w.weg.lesen(json.dumps({'weg': [[math.radians(v) for v in q] for q in posen], 'frei_ab': ab}), 6)

    def arbeiten(self):
        self.w.weg.lesen('{"weg": []}', 6)

    def fahren(self, *posen, bis=1.0):
        """Die Sollwerte gehen sanft von einer Stellung zur nächsten, bei der letzten nur bis zu diesem Teil des Wegs."""
        for i, ziel in enumerate(posen):
            von = np.array(self.treiber.ziel, float)
            weit = np.subtract(ziel, von) * (bis if i == len(posen) - 1 else 1.0)
            schritte = max(50, math.ceil(1.5 * math.radians(np.abs(weit).max()) / SCHNELL * 100))
            for k in range(1, schritte + 1):
                x = k / schritte
                self.treiber.ziel = list(von + weit * x * x * (3.0 - 2.0 * x))
                self.laufen(0.01)

    def seit(self, zeit):
        return [m for m in self.meldungen if m[0] > zeit]


@pytest.mark.parametrize('last', [0.0, 0.85])
def test_from_the_release_to_the_end_of_the_day(last):
    """Freigeben, tragen, arbeiten, tragen, absenken: frei immer genau dann, wenn niemand arbeitet."""
    a = Meldung(last=last)
    assert not [m for m in a.seit(0.5) if m[1]], 'hängend, mit und ohne Freigabe'
    a.ansagen(RUHE, TRAGEN, BEREIT)
    t = a.arm.time
    a.fahren(TRAGEN, BEREIT)
    a.laufen(1.0)
    assert not [m for m in a.seit(t) if m[1]], 'auf dem ganzen Weg und danach, auch mit 0,85 kg'
    a.arbeiten()
    t = a.arm.time
    a.fahren(GEHOBEN, SEITLICH, BEREIT)
    assert all(m[1] for m in a.seit(t)), 'auch zurück in der alten Stellung'
    a.ansagen(BEREIT, TRAGEN)
    t = a.arm.time
    a.fahren(TRAGEN)
    a.laufen(0.5)
    assert not [m for m in a.seit(t) if m[1]]
    t = a.arm.time
    assert a.w.senken('Eine Person schaltet ab.', PERSON)
    while a.w.stufe == SENKT and a.arm.time < t + 20.0:
        a.laufen(0.1)
    assert a.w.stufe == AUS and all(m[1] for m in a.seit(t) if m[0] < a.arm.time - 0.2)
    a.laufen(1.5)
    assert a.w.nicht_frei() is None and a.arm.modes() == [p.MODE_RESET] * 6


@pytest.mark.parametrize('ziel', [GEHOBEN, SEITLICH, (0, 35, 0, 90, 90, 60)])
def test_a_program_that_forgets_to_say_so_is_noticed_within_a_degree(ziel):
    a = Meldung(BEREIT)
    a.meldungen = []
    a.ansagen(BEREIT)
    a.laufen(0.2)
    assert not [m for m in a.meldungen if m[1]]
    a.fahren(ziel, BEREIT)
    frei = [m for m in a.meldungen if not m[1]]
    assert max(np.abs(m[2] - BEREIT).max() for m in frei) < GENAU + 0.6, 'dazu sein Durchhang'
    assert len(frei) < 0.5 * len(a.meldungen) and a.w.nicht_frei()


@pytest.mark.parametrize('gelenk, anschlag', [(1, 20), (3, 60)])
def test_an_arm_that_hits_something_on_its_way_is_not_free(gelenk, anschlag):
    """Etwas steht dort, wovon niemand wusste. Die Sollwerte laufen auf dem Weg weiter, der Arm nicht."""
    a = Meldung()
    a.arm.stops[gelenk] = (a.arm.stops[gelenk][0], math.radians(anschlag))
    a.ansagen(RUHE, BEREIT)
    a.fahren(BEREIT)
    a.laufen(0.5)
    j = CFG.joints[gelenk]
    druck = [m for m in a.meldungen if m[1] and 'drückt' in m[1]]
    assert druck and f'{j.name} drückt' in druck[-1][1] and a.w.nicht_frei()
    vorher = [m for m in a.meldungen if not m[1]][-1]
    assert math.degrees(a.arm.q[gelenk]) == pytest.approx(anschlag, abs=0.1) and vorher[0] < druck[0][0] + 0.2


def test_when_the_computer_dies_a_free_arm_stops_in_the_air():
    """Der ganze Rechner fällt aus, in der Bewegung oder im Stand. Wer frei war, bleibt stehen und drückt nirgends."""
    a, ausfaelle = Meldung(last=0.5), []

    def tag(*handlungen):
        for h in handlungen:
            h()
            ausfaelle.append(copy.deepcopy(a))
    tag(lambda: a.ansagen(RUHE, TRAGEN), lambda: a.fahren(TRAGEN, bis=0.5), lambda: a.fahren(TRAGEN), lambda: a.ansagen(TRAGEN, BEREIT),
        lambda: a.fahren(BEREIT), a.arbeiten, lambda: a.fahren(GEHOBEN, bis=0.4), lambda: a.fahren(GEHOBEN),
        lambda: a.ansagen(GEHOBEN, TRAGEN), lambda: a.fahren(TRAGEN, bis=0.3), lambda: a.laufen(0.5))
    frei = [b.w.nicht_frei() is None for b in ausfaelle]
    assert frei == [True] * 5 + [False] * 3 + [True] * 3
    for b in ausfaelle:
        b.w, b.treiber.lebt = None, False
        b.merken()
        b.laufen(1.0)
        b.haelt(1.0)
        assert all(abs(m.torque) < 0.9 * GRENZEN[m.can_id] for m in b.arm.motors)


def test_the_driver_dies_on_the_way_and_the_arm_stays_free():
    a = Meldung()
    a.ansagen(RUHE, BEREIT)
    a.fahren(BEREIT, bis=0.5)
    a.treiber.lebt = False
    t = a.arm.time
    a.laufen(2.0)
    assert a.w.stufe == PAUSE and not [m for m in a.seit(t) if m[1]]
    a.treiber.lebt = True
    a.laufen(0.5)
    assert a.w.stufe == GEREGELT and a.w.nicht_frei() is None


def test_a_new_guard_waits_for_the_program_to_name_the_way_again():
    a = Meldung(BEREIT)
    a.w = Waechter(CFG, clock=lambda: a.arm.time, stufe=UNKLAR)
    a.meldungen = []
    a.treiber.lebt = False
    assert a.w.nicht_frei()
    for j, m in zip(CFG.joints, a.arm.motors):
        a.w.lage[j.can_id] = a.arm.time, p.decode_feedback(m.feedback(), j.profile)
    a.w.uebernehmen()
    a.laufen(0.5)
    assert a.w.stufe == HAELT and 'arbeitet' in a.w.nicht_frei()
    a.ansagen(BEREIT)                       # das Thema ist gehalten: Lebt das Programm noch, kommt der letzte Weg von selbst wieder
    a.laufen(0.5)
    assert a.w.nicht_frei() is None
