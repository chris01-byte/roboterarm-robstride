"""Wie weit vor einer Fläche der Roboter stehen soll. Ohne ROS."""
import pytest

from roboterarm_planning import standplatz


@pytest.mark.parametrize('hoehe, tiefe, abstand', [
    (0.60, 0.10, 0.28), (0.72, 0.15, 0.28), (0.75, 0.20, 0.28),         # Tische: so nah wie bisher
    (0.79, 0.15, 0.31),
    (0.85, 0.12, 0.40), (0.91, 0.10, 0.43), (0.94, 0.12, 0.43),         # Küchenzeile: weiter weg
    (1.00, 0.08, 0.43), (1.05, 0.12, 0.46),                             # Regalboden in Schulterhöhe
])
def test_the_higher_the_surface_the_further_away(hoehe, tiefe, abstand):
    assert standplatz.bester(hoehe, tiefe) == abstand


@pytest.mark.parametrize('hoehe, tiefe', [(0.75, 0.35), (0.55, 0.22), (0.91, 0.30), (0.45, 0.10), (1.20, 0.10)])
def test_out_of_reach_is_out_of_reach(hoehe, tiefe):
    assert standplatz.bester(hoehe, tiefe) is None


def test_between_two_heights_only_what_works_at_both():
    unten, oben, mitte = (standplatz.bereich(h, 0.34) for h in (0.80, 0.85, 0.82))
    assert mitte == (max(unten[0], oben[0]), min(unten[1], oben[1])) and unten != oben
    links, rechts, dazwischen = (standplatz.bereich(0.75, a) for a in (0.40, 0.43, 0.415))
    assert dazwischen == (max(links[0], rechts[0]), min(links[1], rechts[1]))


def test_the_usual_worktop_is_not_judged_by_a_higher_one():
    """0,92 m ist die übliche Küchenzeile. Mit 0,95 m als nächster Zeile galt sie nur bis 16 cm als greifbar."""
    assert standplatz.bereich(0.92, 0.40) == (0.08, 0.20) and standplatz.bester(0.92, 0.20) == 0.40


def test_the_margin_covers_what_the_head_camera_gets_wrong():
    """Steht der Gegenstand 10 cm hinter der Kante, darf er an jeder Fläche von 0,65 bis 0,95 m 6 cm weiter hinten stehen."""
    for cm in range(65, 96):
        hoehe = cm / 100
        abstand = standplatz.bester(hoehe, 0.10)
        assert standplatz.spielraum(hoehe, abstand, 0.10) >= 0.06 - 1e-9, hoehe


def test_the_table_is_complete():
    t = standplatz.tabelle()
    for hoehe, arten in t['bereiche'].items():
        assert set(arten) == {'waagrecht', 'geneigt'}
        for waagrecht, geneigt in zip(arten['waagrecht'], arten['geneigt'], strict=True):
            assert waagrecht is None or geneigt is not None, hoehe
        assert len(arten['waagrecht']) == len(t['abstaende'])


@pytest.mark.parametrize('hoehe, bereich', [(0.65, (0.05, 0.11)), (0.75, (0.05, 0.14)), (0.77, (0.08, 0.14)), (0.90, (0.08, 0.17)), (0.60, (0.05, 0.05))])
def test_for_putting_down_it_stands_at_the_same_distance_everywhere(hoehe, bereich):
    assert standplatz.abstellen(hoehe) == (0.42, bereich)


@pytest.mark.parametrize('hoehe', [0.45, 0.55, 0.58, 1.10])
def test_too_low_or_too_high_it_cannot_put_down(hoehe):
    assert standplatz.abstellen(hoehe) is None
