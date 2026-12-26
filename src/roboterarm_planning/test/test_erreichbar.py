"""Ist ein Gegenstand von hier aus greifbar, und stimmt die Tabelle der Standplätze noch? Ohne ROS."""
import pytest

pytest.importorskip('roboterarm_nachmessen')
from roboterarm_nachmessen import kuenstlich  # noqa: E402

from roboterarm_planning import standplatz, szene  # noqa: E402
from roboterarm_planning.erreichbar import Pruefer  # noqa: E402
from roboterarm_planning.flaeche import Flaeche  # noqa: E402


@pytest.fixture(scope='module')
def pruefer():
    return Pruefer(kuenstlich.World())


def vor(hoehe, abstand):
    return Flaeche(abstand, 0.0, hoehe, (0.0, 0.0, 0.0)).in_szene(szene.load())


@pytest.mark.parametrize('hoehe, tiefe', [(0.60, 0.08), (0.75, 0.16), (0.85, 0.12), (0.91, 0.08), (0.92, 0.20),
                                           (1.00, 0.08)])
def test_the_table_of_standing_places_still_holds(pruefer, hoehe, tiefe):
    """Ändert sich am Arm etwas, muss tools/greifraum/standplatz.py neu rechnen."""
    abstand = standplatz.bester(hoehe, tiefe)
    for seitlich in (-0.15, -0.05, 0.05):
        gefunden = pruefer.griff(vor(hoehe, abstand), abstand + tiefe, seitlich)
        assert gefunden is not None and gefunden[0].pitch_deg == 0, (abstand, seitlich)


def test_at_a_counter_the_distance_for_tables_is_too_close(pruefer):
    """Aus 28 cm liegt die Dose neben dem Ellbogen, aus 43 cm geht es."""
    gruende = {}
    assert pruefer.griff(vor(0.91, 0.28), 0.28 + 0.08, -0.05, gruende=gruende) is None and 'zu nah' in gruende
    assert pruefer.griff(vor(0.91, 0.43), 0.43 + 0.08, -0.05) is not None


def test_it_says_what_stands_in_the_way(pruefer):
    gruende = {}
    assert pruefer.griff(vor(0.75, 0.28), 0.28 + 0.42, -0.05, gruende=gruende) is None
    assert set(gruende) == {'zu weit'}
