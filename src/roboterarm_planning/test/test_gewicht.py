"""Prüft das Wiegen und die Meldung zum Griff ohne ROS. Wie genau es am Arm mit Reibung wiegt, prüft roboterarm_sim."""
import json
import math

import numpy as np
import pytest
import yaml

from roboterarm_planning import gewicht, griffmeldung
from roboterarm_planning.gewicht import Gewicht, NichtGewogen, Stand, Waage

GRENZEN = (3.0, 20.0, 6.0, 6.0, 3.0, 3.0)
AM_TISCH = tuple(math.radians(v) for v in (-5.5, 37.6, -0.1, 75.4, 89.9, -23.0))
AM_GRIFF = tuple(math.radians(v) for v in (-5.5, 35.6, -0.1, 71.4, 89.9, -17.0))         # etwa 40 mm tiefer
LEER = Stand(AM_GRIFF, (0.1, 6.2, 0.0, 1.0, 0.1, 0.6))


class Zweigelenk:
    """Zwei Stäbe an J2 und J4, so lang wie Ober- und Unterarm. Mehr braucht das Wiegen nicht vom Arm zu wissen."""

    def grasp_point(self, q):
        t = np.eye(4)
        t[2, 3] = -0.33 * math.cos(q[1]) - 0.45 * math.cos(q[1] + q[3])
        return t


@pytest.fixture
def waage():
    return Waage(Zweigelenk(), GRENZEN)


def mit(waage, kg, dazu=(0,) * 6):
    """Der Stand nach dem Anheben mit kg im Greifer. dazu: was die Messung in jedem Gelenk verfälscht, Nm."""
    return Stand(AM_TISCH, tuple(np.array(LEER.momente) + kg * waage.hebel(AM_TISCH) + np.array(dazu)))


@pytest.mark.parametrize('kg', [0.0, 0.2, 0.85, 1.1])
def test_it_finds_the_weight_from_the_torques(waage, kg):
    g = waage.wiegen(LEER, mit(waage, kg))
    assert g.kg == pytest.approx(kg, abs=1e-6) and g.erlaubt_kg == 0.85
    assert g.mindestens is g.rutscht is (kg >= 1.0), 'ab 1 kg kann er durch die Backen rutschen'


@pytest.mark.parametrize('kg, zu_schwer', [(0.85, False), (0.94, False), (0.96, True)])
def test_the_measuring_error_does_not_turn_an_allowed_object_away(waage, kg, zu_schwer):
    assert waage.wiegen(LEER, mit(waage, kg)).zu_schwer is zu_schwer


def test_the_friction_of_the_gearbox_hardly_counts(waage):
    g = waage.wiegen(LEER, mit(waage, 0.5, dazu=(0, 1.6, 0, 0, 0, 0)))
    assert abs(g.kg - 0.5) < 0.03
    allein = 1.6 / waage.hebel(AM_TISCH)[1]
    assert allein > 0.2, 'nach J2 allein wäre das ein großer Fehler'


def test_a_motor_at_its_limit_means_at_least_this_much(waage):
    momente = np.array(mit(waage, 1.0).momente)
    momente[3] = 5.9
    g = waage.wiegen(LEER, Stand(AM_TISCH, tuple(momente)))
    assert g.mindestens and g.zu_schwer


def test_from_where_it_may_slip_fits_the_silicone_jaws(waage):
    """Was die Backen mit der üblichen Kraft auf glattem Metall halten, steht in greifer.yaml. Ändert sich das, muss
    rutscht_ab_kg mit. Darunter liegt, was noch nicht als zu schwer gilt: Was der Arm trägt, rutscht nicht."""
    cfg = pytest.importorskip('roboterarm_greifer.anbindung').config()
    haelt = 2.0 * cfg['attrappe']['reibwert'] * cfg['greifen']['kraft_n'] / gewicht.ERDBESCHLEUNIGUNG
    assert waage.cfg['erlaubt_kg'] + waage.cfg['toleranz_kg'] < waage.cfg['rutscht_ab_kg'] <= haelt < 1.1


def test_without_the_value_nothing_slips(waage):
    cfg = {k: v for k, v in waage.cfg.items() if k != 'rutscht_ab_kg'}
    g = Waage(Zweigelenk(), GRENZEN, cfg).wiegen(LEER, mit(waage, 1.1))
    assert not g.mindestens and not g.rutscht and g.zu_schwer


def test_what_does_not_leave_the_table_weighs_at_least_as_much_as_the_arm_pulls(waage):
    oben = mit(waage, 1.05)
    g = waage.wiegen(Stand(AM_TISCH, LEER.momente), oben)           # der Greifer steht noch, wo er war
    assert g.mindestens and g.zu_schwer and g.kg == pytest.approx(1.05)
    with pytest.raises(NichtGewogen, match='nicht hochgekommen'):
        waage.wiegen(Stand(AM_TISCH, LEER.momente), mit(waage, 0.1))


def test_how_far_the_arm_hangs_below_its_set_point(waage):
    assert waage.durchhang(AM_TISCH, AM_GRIFF) == pytest.approx(waage.hoehe(AM_TISCH) - waage.hoehe(AM_GRIFF))
    assert waage.durchhang(AM_TISCH, AM_GRIFF) > 0.02 and waage.durchhang(AM_GRIFF, AM_TISCH) == 0.0


def test_nothing_lighter_than_nothing(waage):
    assert waage.wiegen(LEER, mit(waage, -0.05)).kg == 0.0


def test_the_calibration_factor_counts(waage):
    waage.cfg = dict(waage.cfg, eichung=1.1)
    assert waage.wiegen(LEER, mit(waage, 0.8)).kg == pytest.approx(0.88)


@pytest.mark.parametrize('voll', [Stand(AM_TISCH, (0.0, float('nan'), 0.0, 2.0, 0.0, 0.0)),
                                  Stand((0.0,) * 6, LEER.momente)], ids=['kein Moment', 'der Arm hängt'])
def test_without_a_usable_reading_there_is_no_weight(waage, voll):
    with pytest.raises(NichtGewogen):
        waage.wiegen(LEER, voll)


@pytest.mark.parametrize('falsch', [{'reibung_nm': [0.1] * 5}, {'reibung_nm': [0.0] * 6}, {'erlaubt_kg': 0}, {'eichung': 0},
                                    {'toleranz_kg': -0.1}, {'grenze_anteil': 1.2}])
def test_wrong_settings_are_refused(tmp_path, falsch):
    datei = tmp_path / 'gewicht.yaml'
    datei.write_text(yaml.safe_dump(gewicht.einstellungen() | falsch), encoding='utf-8')
    with pytest.raises(ValueError, match='gewicht.yaml'):
        gewicht.einstellungen(datei)


# ---- arm/griff --------------------------------------------------------------------------------------------------------

GEWOGEN = Gewicht(1.6234, False, 0.85, True)


@pytest.mark.parametrize('ergebnis', griffmeldung.ERGEBNISSE)
@pytest.mark.parametrize('gegenstand', ['Dose', None])
def test_every_result_has_a_sentence_for_the_person(ergebnis, gegenstand):
    m = json.loads(json.dumps(griffmeldung.meldung(ergebnis, gegenstand, GEWOGEN, zeit=5.0)))
    assert m['ergebnis'] == ergebnis and m['gegenstand'] == gegenstand and m['schema_version'] == 1 and m['zeit'] == 5.0
    assert m['text'].endswith('.') and 'None' not in m['text'] and len(m['text']) < 220
    assert m['id'] != griffmeldung.meldung(ergebnis, gegenstand, GEWOGEN)['id'], 'jede Meldung ist eine eigene'


def test_too_heavy_says_how_heavy_and_how_much_is_allowed():
    m = griffmeldung.meldung('zu_schwer', 'Dose', GEWOGEN)
    assert m['text'] == ('„Dose“ ist zu schwer: etwa 1,6 kg. Der Arm darf höchstens 0,85 kg heben. Der Gegenstand steht '
                         'wieder an seinem Platz.')
    assert (m['gewicht_kg'], m['erlaubt_kg'], m['gewicht_mindestens']) == (1.62, 0.85, False)
    fest = griffmeldung.meldung('zu_schwer', None, Gewicht(1.4, True, 0.85, True))
    assert fest['gewicht_mindestens'] and 'mindestens 1,4 kg, oder etwas hält den Gegenstand fest' in fest['text']
    rutscht = griffmeldung.meldung('zu_schwer', 'Dose', Gewicht(1.2, True, 0.85, True, rutscht=True))
    assert rutscht['gewicht_mindestens'] and 'zu schwer: mindestens 1,2 kg. Der Arm' in rutscht['text']
    with pytest.raises(ValueError):
        griffmeldung.meldung('zu_schwer', 'Dose')


def test_without_weighing_there_is_no_weight_in_the_message():
    m = griffmeldung.meldung('nicht_gefunden', 'Becher')
    assert m['gewicht_kg'] is None and m['erlaubt_kg'] is None and m['gewicht_mindestens'] is False and m['ort'] is None


def test_the_robot_learns_where_the_object_really_stands():
    m = json.loads(json.dumps(griffmeldung.meldung('nicht_erreichbar', 'Dose', ort=np.array([0.81234, -0.3, 0.75]))))
    assert m['ort'] == {'rahmen': 'base_footprint', 'x': 0.812, 'y': -0.3, 'z': 0.75}
