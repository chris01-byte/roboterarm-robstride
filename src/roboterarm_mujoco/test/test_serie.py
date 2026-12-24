"""Auswertung der Griffserie (C6), ohne Simulation. Braucht eine ROS-Umgebung, startet aber keinen Knoten."""
import sys
from pathlib import Path

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('moveit_msgs')

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'roboterarm_bringup' / 'test'))

import ablauf_greifen  # noqa: E402
import ablauf_serie  # noqa: E402


class Pruefer:
    """Steht für Check: zählt nur mit."""

    def __init__(self):
        self.failed, self.texte = 0, []

    def ok(self, condition, text, detail=''):
        self.failed += 0 if condition else 1
        self.texte.append((bool(condition), text, detail))
        return condition


def griffe(gut, schlecht, halt=True):
    basis = {'art': 'dose', 'platz': 1, 'messung_mm': 0.2}
    return [dict(basis, bestanden=True) for _ in range(gut)] + [dict(basis, bestanden=False, halt=halt) for _ in range(schlecht)]


@pytest.mark.parametrize('gut, schlecht, halt, fehler', [(90, 0, True, 0), (81, 9, True, 0), (80, 10, True, 1),
                                                         (89, 1, False, 1), (10, 80, False, 2)])
def test_bestanden_ab_90_prozent_und_nur_wenn_jeder_fehler_im_halt_endet(gut, schlecht, halt, fehler):
    c, report = Pruefer(), {'griffe': griffe(gut, schlecht, halt), 'fehlerfaelle': []}
    ablauf_serie.auswerten(c, report)
    assert c.failed == fehler and (report['bestanden'], report['griffe_gesamt']) == (gut, 90)


def test_nur_neue_stoesse_zaehlen():
    vorher = [['arm_link6', 'tisch', 1, 12.0, 3.0]]
    assert ablauf_serie.neue_stoesse(vorher, vorher) == []
    assert ablauf_serie.neue_stoesse(vorher, [['arm_link6', 'tisch', 1, 15.0, 3.0]]) == [], 'derselbe Stoß, nur länger'
    assert ablauf_serie.neue_stoesse(vorher, [['arm_link6', 'tisch', 2, 15.0, 9.0], ['arm_finger_1', 'tisch', 1, 4.0, 9.1]]) \
        == ['arm_link6 an tisch mit 15 N', 'arm_finger_1 an tisch mit 4 N']


def test_zehn_verschiedene_plaetze_und_die_serie_hat_90_griffe():
    assert len(set(ablauf_serie.PLAETZE)) == 10 and ablauf_serie.UNERREICHBAR not in ablauf_serie.PLAETZE
    assert len(ablauf_serie.PLAETZE) * len(ablauf_serie.ARTEN) * 3 == 90


@pytest.mark.parametrize('art, seite, platz, von, bis', [('dose', None, None, 63, 67), ('becher', None, None, 63, 67),
                                                         ('schachtel', 0.0415, 0.0415, 38, 43.5),
                                                         ('schachtel', 0.0585, 0.0680, 58, 70)])
def test_erlaubte_weite_im_griff(art, seite, platz, von, bis):
    """Eine Schachtel, die über die lange Seite schräg im Griff bleibt, darf bis zu ihrem Platzbedarf breiter sein."""
    from types import SimpleNamespace

    from roboterarm_nachmessen import kuenstlich
    welt, lage = SimpleNamespace(cfg=kuenstlich.config()), SimpleNamespace(side=seite, width=platz)
    assert [1000 * v for v in ablauf_greifen.between_the_jaws(welt, art, lage)] == pytest.approx([von, bis])
