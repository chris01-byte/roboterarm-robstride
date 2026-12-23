"""Die Studie zur Greifkraft (M4): Regel, Grenze beim Anheben, Mehrbedarf beim Tragen, Stromausfall am Tisch.

Braucht mujoco, xacro, numpy und scipy, kein ROS und keine Hardware. Ohne mujoco (Jetson) übersprungen.
"""
import pytest

pytest.importorskip('mujoco')

from roboterarm_mujoco import studie  # noqa: E402

VORGABE, UNGUENSTIG = studie.FAELLE[0], next(f for f in studie.FAELLE if f[0].startswith('ungünstig'))


def test_faelle_aendern_nur_die_genannten_annahmen():
    greifer, werte = studie.werte_fuer(('x', 0.4, 1.3, 60.0))
    vorher = studie.quellen()[3]['attrappe']
    a = greifer['attrappe']
    assert a['reibwert'] == 0.4 and a['steifigkeit_n_mm'] == 60.0
    assert a['massen_kg']['dose'] == pytest.approx(1.3 * vorher['massen_kg']['dose'])
    assert {k: v for k, v in a.items() if k not in ('reibwert', 'massen_kg', 'steifigkeit_n_mm')} == \
        {k: v for k, v in vorher.items() if k not in ('reibwert', 'massen_kg', 'steifigkeit_n_mm')}
    assert studie.regel(studie.werte_fuer(VORGABE)[0], 'dose') == pytest.approx(0.40 * 9.81 / 1.2)
    ohne = studie.werte_fuer(VORGABE)
    assert ohne[0] == studie.quellen()[3] and ohne[1] == studie.quellen()[4], 'die Vorgabe rechnet mit den Dateien'


def test_grenze_beim_anheben_liegt_nah_an_der_regel_und_tragen_braucht_mehr():
    mindest = studie.regel(studie.werte_fuer(VORGABE)[0], 'dose')
    assert studie.rutschen('dose', VORGABE, 1.2 * mindest, tragen=False) < 1.0
    assert studie.rutschen('dose', VORGABE, 0.9 * mindest, tragen=False) > 1.0
    assert studie.rutschen('dose', VORGABE, 1.05 * mindest, tragen=True) > 1.0
    assert studie.rutschen('dose', VORGABE, 1.4 * mindest, tragen=True) < 1.0


@pytest.mark.parametrize('art', ['dose', 'becher', 'schachtel'])
def test_20_n_tragen_auch_den_unguenstigsten_fall(art):
    """Reibwert 0,4 und 30 % mehr Masse: Mit der halben Vorgabe rutscht noch nichts."""
    assert studie.rutschen(art, UNGUENSTIG, studie.VORGABE_N / 2, tragen=True) < 1.0


def test_stromausfall_am_tisch():
    """Anders als in der Attrappe fällt der Arm nicht durch die Platte. Die Dose bleibt im Griff, die Spindel hemmt."""
    faelle = {f[0]: f for f in studie.AUSFAELLE}
    mit_dose = studie.stromausfall(faelle['Tragen am Tisch mit Dose'])
    (was, worauf), wann, tempo = mit_dose['treffer'][0]
    assert (was, worauf) == ('Dose', 'tisch') and 0.05 < wann < 0.3 and 0.5 < tempo < 2.5
    assert mit_dose['gehalten'] and mit_dose['ruhe_s'] is not None
    assert studie.stromausfall(faelle['Kamera vorn'])['treffer'] == [], 'vor dem Tisch stößt der Arm nirgends an'
