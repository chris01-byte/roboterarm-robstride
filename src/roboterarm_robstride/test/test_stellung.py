"""Prüft, dass joint_states die gemessene Stellung sagt oder schweigt, auch wenn der Treiber es nicht tut (stellung.py)."""
import math
import time

import pytest

from bus_mit_motoren import warte
from roboterarm_robstride import joints
from roboterarm_robstride import protocol as p
from roboterarm_robstride.stellung import Stellung
from roboterarm_robstride.waechter import GEREGELT, ohne_strom, winkel_einwand

CFG = joints.load()
MOTOREN = [j.can_id for j in CFG.joints]
AB_WERK = {j.can_id: j.profile.torque for j in CFG.joints}              # so stehen die Momentgrenzen nach einem Stromausfall
EIGENE = {j.can_id: j.limit_torque for j in CFG.joints}                 # und so nach einer Freigabe
GEHOBEN = {m: math.radians(w) for m, w in zip(MOTOREN, (0.0, 35.0, 0.0, 89.0, 90.0, -20.0))}
HAENGT = dict.fromkeys(MOTOREN, 0.0)
NETZTEIL = ['-p', 'akku_warnung_v:=0.0', '-p', 'akku_ablegen_v:=0.0']
UMDREHUNG = CFG.by_can_id(2).turn


class Uhr:
    t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def uhr():
    return Uhr()


@pytest.fixture
def s(uhr):
    return Stellung(CFG.joints, winkel_einwand, ohne_strom, uhr)


def laeuft(s, uhr, sekunden, winkel, grenzen, ohne=()):
    """Zehnmal in der Sekunde meldet jeder Motor seinen Winkel, und der Wächter prüft, solange er es noch nicht glaubt."""
    for _ in range(round(sekunden * 10)):
        uhr.t += 0.1
        for m, q in winkel.items():
            if m not in ohne:
                s.messung(m, q)
        if not s.glaubwuerdig:
            s.pruefen(grenzen)
    return s.jetzt() and s.jetzt()[1]


def test_after_power_on_a_hanging_arm_is_reported_once_it_hangs_still(s, uhr):
    assert s.jetzt() is None and 'Kein Motor antwortet' in s.schweigt()
    assert laeuft(s, uhr, 0.4, HAENGT, AB_WERK) is None and 'prüft noch' in s.schweigt()
    assert laeuft(s, uhr, 0.3, HAENGT, AB_WERK) == [0.0] * 6 and s.schweigt() is None


def test_an_arm_that_swings_is_not_reported_yet(s, uhr):
    for n in range(20):
        laeuft(s, uhr, 0.1, {**HAENGT, 2: 0.08 * (-1) ** (n // 5)}, AB_WERK)
    assert s.jetzt() is None and 'bewegt sich noch' in s.schweigt()


@pytest.mark.parametrize('falsch', [UMDREHUNG, -UMDREHUNG, math.radians(30.0)])
def test_after_a_power_failure_it_does_not_believe_just_anything(s, uhr, falsch):
    """J2 kann eine ganze Umdrehung daneben liegen, mitten im erlaubten Bereich. Oder der Arm liegt auf, dann weiß es niemand."""
    assert laeuft(s, uhr, 3.0, {**HAENGT, 2: falsch}, AB_WERK) is None and 'arm_j2' in s.schweigt()
    assert laeuft(s, uhr, 1.0, HAENGT, AB_WERK) == [0.0] * 6, 'hängt er, geht es'


def test_moved_by_hand_afterwards_it_is_still_true(s, uhr):
    laeuft(s, uhr, 1.0, HAENGT, AB_WERK)
    for grad in range(0, 45, 3):
        assert laeuft(s, uhr, 0.1, {**HAENGT, 2: math.radians(grad)}, AB_WERK)[1] == pytest.approx(math.radians(grad))


@pytest.mark.parametrize('grenzen, glaubt', [(EIGENE, True), (AB_WERK, False)])
def test_after_a_silence_it_checks_again(s, uhr, grenzen, glaubt):
    """Steht in den Motoren noch die Grenze des Wächters, hatten sie die ganze Zeit Strom, und nur der Bus war weg."""
    s.freigegeben()
    for m, q in GEHOBEN.items():
        s.messung(m, q)
    s.freigegeben()
    assert laeuft(s, uhr, 0.3, GEHOBEN, EIGENE) == list(GEHOBEN.values())
    uhr.t += 0.5
    assert s.jetzt() is None
    assert (laeuft(s, uhr, 1.0, GEHOBEN, grenzen) == list(GEHOBEN.values())) == glaubt


def test_one_silent_motor_silences_it(s, uhr):
    laeuft(s, uhr, 1.0, HAENGT, AB_WERK)
    assert laeuft(s, uhr, 0.3, HAENGT, AB_WERK, ohne=(4,)) is None and s.schweigt() == 'arm_j4 antwortet nicht.'
    assert laeuft(s, uhr, 1.0, HAENGT, AB_WERK) == [0.0] * 6


def test_an_older_reading_changes_nothing(s, uhr):
    laeuft(s, uhr, 1.0, HAENGT, AB_WERK)
    s.messung(2, 1.0, uhr.t - 0.05)
    assert s.jetzt()[1] == [0.0] * 6


def gradzahlen(werte):
    return [round(math.degrees(q), 1) for q in werte]


@pytest.mark.parametrize('knoten', [NETZTEIL], indirect=True)
def test_switched_off_the_guard_says_where_the_arm_is(knoten):
    """Ohne den Treiber, zehnmal in der Sekunde, und die Motoren fragt er dafür nur."""
    dienst, welt = knoten
    assert warte(lambda: len(welt.stellungen) > 3)
    welt.winkel[2] = math.radians(12.0)                         # jemand hebt ihn von Hand an
    assert warte(lambda: gradzahlen(welt.stellungen[-1][2])[1] == 12.0, 1.0)
    zeiten = [t for t, *_ in welt.stellungen]
    assert max(b - a for a, b in zip(zeiten, zeiten[1:])) < 0.3 and {wer for _, wer, _ in welt.stellungen} == {'arm_waechter'}
    assert not welt.andere and {i for *_, i in welt.fragen} <= {p.PARAM_VBUS, p.PARAM_MECH_POS, p.PARAM_LIMIT_TORQUE}


@pytest.mark.parametrize('knoten', [NETZTEIL], indirect=True)
def test_the_time_is_that_of_the_reading(knoten):
    """Der L2 von HomeMY rechnet die Stellung auf die Zeit seiner Wolke um."""
    dienst, welt = knoten
    assert warte(lambda: len(welt.stellungen) > 3) and all(-0.01 < alter < 0.08 for alter in welt.alter), welt.alter
    davor = dienst.lauscher.uhrzeit(0.2)
    jetzt = dienst.get_clock().now().nanoseconds * 1e-9
    assert jetzt - (davor.sec + davor.nanosec * 1e-9) == pytest.approx(0.2, abs=0.05)


@pytest.mark.parametrize('knoten', [NETZTEIL], indirect=True)
def test_only_one_of_the_two_speaks_and_nobody_waits_long(knoten):
    dienst, welt = knoten
    welt.grenzen, welt.winkel = dict(EIGENE), dict(GEHOBEN)
    assert warte(lambda: welt.stellungen)
    dienst.w.stufe, welt.treiber, welt.in_run = GEREGELT, list(GEHOBEN.values()), True
    assert warte(lambda: len([1 for _, wer, _ in welt.stellungen if wer == 'treiber']) > 30)
    vorher = len(welt.stellungen)
    assert warte(lambda: len(welt.stellungen) > vorher + 100) and {wer for _, wer, _ in welt.stellungen[vorher:]} == {'treiber'}
    assert dienst.ohne_stellung is None
    welt.treiber = None                                         # er stürzt ab
    assert warte(lambda: welt.stellungen[-1][1] == 'arm_waechter', 2.0)
    zeiten = [t for t, *_ in welt.stellungen]
    assert max(b - a for a, b in zip(zeiten, zeiten[1:])) < 0.3
    assert gradzahlen(welt.stellungen[-1][2]) == gradzahlen(GEHOBEN.values())
    vorher, welt.treiber = len(welt.stellungen), [float('nan')] * 6     # er läuft wieder, weiß aber noch nichts
    assert warte(lambda: len([1 for _, wer, _ in welt.stellungen[vorher:] if wer == 'arm_waechter']) > 5)


@pytest.mark.parametrize('knoten', [NETZTEIL], indirect=True)
def test_once_the_motors_are_silent_the_driver_does_not_repeat_the_last_pose(knoten):
    """Löst nur die Sicherung des Arms aus, fällt er, und die Räder von HomeMY fahren weiter. Der Treiber wiederholte 5 s lang die Stellung
    von davor. Kommen die Motoren vorher wieder, geht es ohne Person weiter."""
    dienst, welt = knoten
    welt.grenzen, welt.winkel = dict(EIGENE), dict(GEHOBEN)
    assert warte(lambda: welt.stellungen)
    dienst.w.stufe, welt.treiber, welt.in_run = GEREGELT, list(GEHOBEN.values()), True
    assert warte(lambda: welt.stellungen[-1][1] == 'treiber')
    warte(lambda: False, 1.0)
    assert welt.melder
    ab, welt.antwortet = time.monotonic(), False
    assert warte(lambda: not welt.melder, 2.0)
    warte(lambda: False, 0.5)
    assert 0.4 < welt.stellungen[-1][0] - ab < 1.0 and 'antwortet' in dienst.ohne_stellung
    ab, welt.antwortet = time.monotonic(), True
    assert warte(lambda: any(t > ab and wer == 'treiber' for t, wer, _ in list(welt.stellungen)), 3.0) and welt.melder
    assert min(t for t, *_ in list(welt.stellungen) if t > ab) - ab < 0.6, 'bis einer von beiden wieder etwas sagt'


@pytest.mark.parametrize('knoten', [NETZTEIL], indirect=True)
def test_with_wrong_turns_it_keeps_silent_and_says_why(knoten):
    dienst, welt = knoten
    welt.winkel[2] = UMDREHUNG
    assert warte(lambda: 'arm_j2' in str(dienst.ohne_stellung)) and not welt.stellungen


@pytest.mark.parametrize('knoten', [NETZTEIL], indirect=True)
def test_without_power_it_stops_asking_for_angles(knoten):
    """Ohne Strom bestätigt niemand auf dem Bus, und jeder Rahmen bliebe im Adapter hängen."""
    dienst, welt = knoten
    assert warte(lambda: welt.stellungen)
    welt.antwortet = False
    assert warte(lambda: 'Kein Motor antwortet' in str(dienst.ohne_stellung), 3.0)
    warte(lambda: False, 1.5)
    welt.fragen.clear()
    warte(lambda: False, 2.0)
    assert {i for *_, i in welt.fragen} <= {p.PARAM_VBUS} and 1 <= len(welt.fragen) <= 5
    welt.antwortet, vorher = True, len(welt.stellungen)
    assert warte(lambda: len(welt.stellungen) > vorher, 4.0), 'mit dem Strom kommt auch die Meldung wieder'
