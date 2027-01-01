"""Prüft, ab wann der Akku als leer gilt, und dass der Wächter den Arm vorher ablegt (akku.py)."""
import threading
import time
from types import SimpleNamespace

import pytest

from roboterarm_robstride import joints
from roboterarm_robstride import protocol as p
from roboterarm_robstride.akku import GUT, LEER, NIEDRIG, UNBEKANNT, Akku
from roboterarm_robstride.waechter import AUS, GEREGELT, HAELT, PAUSE, SENKT, Waechter

CFG = joints.load()
HOST = 253
MOTOREN = [j.can_id for j in CFG.joints]
AKKU = ['-p', 'akku_warnung_v:=35.0', '-p', 'akku_ablegen_v:=33.0']
NETZTEIL = ['-p', 'akku_warnung_v:=0', '-p', 'akku_ablegen_v:=0']           # auch ohne Komma


class Uhr:
    t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def uhr():
    return Uhr()


@pytest.fixture
def akku(uhr):
    return Akku(35.0, 33.0, uhr)


def voll(akku):
    """gut, niedrig, leer oder unbekannt."""
    return akku.lage()[1]


def messen(akku, uhr, sekunden, volt, falsch=None):
    """Zweimal in der Sekunde meldet der nächste Motor volt(s seit Beginn). Gibt (s, Stufe) bei jedem Wechsel zurück."""
    wechsel, beginn = [], uhr.t
    for n in range(int(sekunden * 2)):
        uhr.t += 0.5
        motor = MOTOREN[n % 6]
        akku.messung(motor, falsch if falsch and motor == 3 else volt(uhr.t - beginn) if callable(volt) else volt)
        if not wechsel or voll(akku) != wechsel[-1][1]:
            wechsel.append((uhr.t - beginn, voll(akku)))
    return wechsel


def still(akku, uhr, sekunden):
    """Niemand meldet etwas. Der Wächter sieht trotzdem weiter nach."""
    for _ in range(round(sekunden * 10)):
        uhr.t += 0.1
        akku.lage()


def test_an_emptying_battery_warns_first_and_is_empty_before_it_switches_off(akku, uhr):
    """Vom vollen Akku gleichmäßig leer, 3 V in der Minute. Das ist schneller, als ihn der Roboter leeren kann."""
    (_, unbekannt), (_, gut), (warnt, niedrig), (legt_ab, leer) = messen(akku, uhr, 200.0, lambda s: 36.0 - 0.05 * s)
    assert (unbekannt, gut, niedrig, leer) == (None, GUT, NIEDRIG, LEER)
    assert 34.5 < 36.0 - 0.05 * warnt <= 35.0 and 32.5 < 36.0 - 0.05 * legt_ab <= 33.0


@pytest.mark.parametrize('einbruch', [29.0, 47.0])
def test_a_short_dip_or_peak_changes_nothing(akku, uhr, einbruch):
    """Die Räder fahren an oder bremsen."""
    assert [s for _, s in messen(akku, uhr, 20.0, 36.0)] == [None, GUT]
    for _ in range(3):
        assert messen(akku, uhr, 3.0, einbruch) == [(0.5, GUT)] and messen(akku, uhr, 7.0, 36.0) == [(0.5, GUT)]


def test_a_dip_hides_no_empty_battery(akku, uhr):
    """Bremst der Roboter immer wieder, steigt die Spannung jedes Mal kurz. Leer ist der Akku trotzdem."""
    messen(akku, uhr, 20.0, lambda s: 40.0 if s % 10.0 < 3.0 else 32.5)
    assert voll(akku) == LEER


@pytest.mark.parametrize('falsch', [22.0, 59.0])
def test_one_motor_that_measures_wrong_changes_nothing(akku, uhr, falsch):
    assert messen(akku, uhr, 60.0, 36.0, falsch)[-1][1] == GUT
    assert messen(akku, uhr, 60.0, 32.5, falsch)[-1][1] == LEER


def test_without_answers_it_knows_nothing(akku, uhr):
    messen(akku, uhr, 20.0, 32.0)
    still(akku, uhr, 12.0)
    assert akku.lage() == (None, None, None)
    still(akku, uhr, 2.0)
    for motor in (1, 2, 1, 2, 1, 2, 1):                     # zwei Motoren sind zu wenig
        akku.messung(motor, 32.0)
    assert voll(akku) == UNBEKANNT
    for wert in (float('nan'), 0.0, 1e9):                   # das ist keine Spannung
        akku.messung(4, wert)
    assert voll(akku) == UNBEKANNT
    akku.messung(4, 32.0)
    assert voll(akku) == LEER


def test_it_counts_as_charged_only_with_some_distance(akku, uhr):
    """Ohne Last erholt sich ein Akku ein wenig. Sonst legte sich der Arm ab und ließe sich gleich wieder freigeben, hin und her."""
    for volt, stufe in ((32.9, LEER), (33.3, LEER), (33.6, NIEDRIG), (35.3, NIEDRIG), (35.6, GUT), (35.1, GUT), (34.9, NIEDRIG)):
        messen(akku, uhr, 15.0, volt)
        assert voll(akku) == stufe, volt


def test_at_a_power_supply_it_only_measures(uhr):
    netzteil = Akku(0.0, 0.0, uhr)
    messen(netzteil, uhr, 20.0, 24.0)
    assert netzteil.lage() == (24.0, None, None) and netzteil.eingestellt
    uhr.t += 60.0
    assert netzteil.lage() == (None, None, None)


@pytest.mark.parametrize('warnung, ablegen', [(33.0, 35.0), (35.0, 35.0), (35.0, 0.0), (0.0, 33.0), (35.0, 12.0), (80.0, 33.0)])
def test_limits_that_make_no_sense_are_refused(warnung, ablegen):
    with pytest.raises(ValueError, match='Akku'):
        Akku(warnung, ablegen)
    assert not Akku(None, 33.0).eingestellt and not Akku().eingestellt


@pytest.mark.parametrize('stufe', [GEREGELT, PAUSE, HAELT])
def test_an_empty_battery_lowers_the_arm_and_a_low_one_does_not(uhr, stufe):
    w = Waechter(CFG, clock=uhr, versorgung=Akku(35.0, 33.0, uhr))
    w.soll = {j.can_id: p.make_motion(j.can_id, j.profile, 0.4, 0.0, 0.0, j.kp, j.kd) for j in CFG.joints}
    w.stufe = stufe
    messen(w.akku, uhr, 20.0, 34.0)
    w.pruefen()
    assert w.stufe == stufe and w.zustand()['akku'] == NIEDRIG and '34,0 V' in w.zustand()['akku_text']
    messen(w.akku, uhr, 20.0, 32.8)
    w.pruefen()
    z = w.zustand()
    assert w.stufe == SENKT and '32,8 V' in z['grund'] and (z['akku'], z['spannung_v']) == (LEER, 32.8)
    assert len(w.takt()) == 6 and not w.nicht_frei() is None


def test_a_hanging_arm_stays_as_it_is(uhr):
    w = Waechter(CFG, clock=uhr, versorgung=Akku(35.0, 33.0, uhr))
    messen(w.akku, uhr, 20.0, 32.0)
    w.pruefen()
    assert w.stufe == AUS and w.takt() == []


@pytest.mark.parametrize('stufe, sagt_es', [(GEREGELT, True), (PAUSE, True), (HAELT, True), (AUS, False)])
def test_it_says_so_when_the_motors_stop_reporting_their_voltage(uhr, stufe, sagt_es):
    """Der Bus geht, nur die Spannung kommt nicht mehr. Ohne Hinweis merkte niemand, dass der Schutz fehlt. Ist der Arm aus, darf auch
    sein Strom aus sein."""
    w = Waechter(CFG, clock=uhr, versorgung=Akku(35.0, 33.0, uhr))
    w.stufe = stufe
    uhr.t += 4.9
    assert w.zustand()['akku'] is None, 'gleich nach dem Start hat noch niemand geantwortet'
    messen(w.akku, uhr, 20.0, 36.0)
    still(w.akku, uhr, 12.0)
    w.pruefen()
    assert w.zustand()['akku'] is None, 'das kann noch ein kurzer Aussetzer sein'
    still(w.akku, uhr, 1.0)
    w.pruefen()
    z = w.zustand()
    assert (z['akku'] == UNBEKANNT, 'melden ihre Spannung nicht mehr' in str(z['akku_text'])) == (sagt_es, sagt_es)
    assert z['spannung_v'] is None and w.stufe == stufe, 'ablegen soll er ihn deshalb nicht'
    messen(w.akku, uhr, 20.0, 36.0)
    assert w.zustand()['akku'] == GUT and w.zustand()['akku_text'] is None


@pytest.mark.parametrize('volt', [36.0, 34.0, 32.0])
def test_a_reading_that_expires_while_it_calculates_does_no_harm(volt):
    """Die Uhr läuft auch zwischen zwei Zeilen weiter. Ein Fehler hier beendete den Wächter, und der hält den Arm."""
    class Laeuft(Uhr):
        def __call__(self):
            self.t += 0.01
            return self.t
    gesehen = set()
    for versatz in range(20):                               # so verfällt einmal auch genau zwischen diesen zwei Zeilen ein Wert
        uhr = Laeuft()
        w = Waechter(CFG, clock=uhr, versorgung=Akku(35.0, 33.0, uhr))
        w.soll = {j.can_id: p.make_motion(j.can_id, j.profile, 0.4, 0.0, 0.0, j.kp, j.kd) for j in CFG.joints}
        messen(w.akku, uhr, 20.0, volt)
        uhr.t += 7.0 + 0.01 * versatz
        for _ in range(40):
            w.stufe = GEREGELT
            w.pruefen()
            z = w.zustand()
            gesehen.add((z['akku'], z['spannung_v']))
    assert len(gesehen) == 2 and all((a is None) == (v is None) for a, v in gesehen), gesehen


@pytest.fixture
def knoten(request):
    """Der Knoten des Wächters, dazu ein Bus, an dem sechs Motoren nur antworten. Gibt (Knoten, Welt) zurück."""
    rclpy = pytest.importorskip('rclpy')
    from can_msgs.msg import Frame as CanFrame
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import Float32
    from roboterarm_robstride import waechter_node as wn
    from roboterarm_robstride.can_topics import from_msg, to_msg
    rclpy.init(args=['--ros-args', '-p', 'heimnetz_erlaubt:=true', *request.param])
    weg = wn.Weiterleitung(Waechter(CFG), threading.Lock())
    dienst = wn.WaechterNode(weg.w, weg.lock, weg, CFG)
    bus = rclpy.create_node('bus')
    welt = SimpleNamespace(volt=36.0, gefragt=[], andere=[], gemeldet=[], antwortet=True, verzug=0.0)
    zurueck = bus.create_publisher(CanFrame, 'from_can_bus', 50)

    def rahmen(msg):
        f = from_msg(msg)
        if f.type != p.TYPE_READ_PARAM or int.from_bytes(f.data[:2], 'little') != p.PARAM_VBUS:
            welt.andere.append(f)
            return
        welt.gefragt.append((time.monotonic(), f.destination, f.area & 0xFF))
        if welt.antwortet:
            time.sleep(welt.verzug)
            zurueck.publish(to_msg(p.make_param_reply(f.destination, f.area & 0xFF, p.PARAM_VBUS, welt.volt), msg.header.stamp))
    bus.create_subscription(CanFrame, 'to_can_bus', rahmen, 50)
    bus.create_subscription(Float32, 'arm/spannung', lambda m: welt.gemeldet.append(m.data), 10)
    faeden = []
    for n in (bus, dienst, weg):
        ex = SingleThreadedExecutor()
        ex.add_node(n)
        faeden.append((ex, threading.Thread(target=ex.spin, daemon=True)))
        faeden[-1][1].start()
    try:
        yield dienst, welt
    finally:
        for ex, faden in faeden:
            ex.shutdown()
            faden.join(2.0)
        for n in (dienst, weg, bus):
            n.destroy_node()
        rclpy.shutdown()


def warte(bedingung, frist=12.0):
    ende = time.monotonic() + frist
    while not bedingung() and time.monotonic() < ende:
        time.sleep(0.05)
    return bedingung()


@pytest.mark.parametrize('knoten', [AKKU], indirect=True)
def test_the_guard_asks_one_motor_after_the_other_and_reports_the_voltage(knoten):
    dienst, welt = knoten
    assert warte(lambda: welt.gemeldet) and welt.gemeldet[-1] == pytest.approx(36.0)
    assert dienst.w.zustand()['akku'] == GUT and not welt.andere, 'im Ruhezustand schickt er den Motoren nichts außer der Frage'
    assert warte(lambda: len(welt.gefragt) >= 8)
    zeiten, motoren, absender = zip(*welt.gefragt[:8])
    assert sorted(motoren[:6]) == MOTOREN and set(absender) == {HOST}, 'mit der Nummer des Treibers, sonst antwortet ihm niemand mehr'
    assert min(b - a for a, b in zip(zeiten, zeiten[1:])) > 0.3


@pytest.mark.parametrize('knoten', [AKKU], indirect=True)
def test_an_answer_that_comes_late_still_counts(knoten):
    """Auf einem überlasteten Rechner antwortet die Attrappe erst nach einigen Zehntelsekunden."""
    dienst, welt = knoten
    welt.verzug = 0.25
    assert warte(lambda: welt.gemeldet) and dienst.w.zustand()['akku'] == GUT
    assert len(dienst.w.akku._werte) >= 0.6 * len(welt.gefragt), 'und nicht nur jede dritte'


@pytest.mark.parametrize('knoten, volt, antwortet, wort', [
    ([], 36.0, True, 'akku_ablegen_v'), (AKKU, 34.5, True, '34,5 V'), (AKKU, 32.0, True, 'zu leer, 32,0 V'), (AKKU, 36.0, False, 'melden ihre Spannung nicht'),
    (AKKU, 36.0, True, None), (NETZTEIL, 24.0, True, None)], indirect=['knoten'])
def test_no_release_with_a_low_battery_or_without_knowing_it(knoten, volt, antwortet, wort):
    dienst, welt = knoten
    welt.volt, welt.antwortet = volt, antwortet
    dienst.cm = SimpleNamespace(wait_for_service=lambda timeout_sec: False)         # weiter kommt er hier nicht
    gut, text = dienst.freigeben()
    assert not gut and (wort in text if wort else text == 'controller_manager antwortet nicht'), text


@pytest.mark.parametrize('knoten', [AKKU], indirect=True)
def test_a_raised_arm_may_still_be_brought_home_with_a_low_battery(knoten):
    """Hält der Wächter den Arm nach einem Fehler, wäre es schlechter, ihn oben zu lassen."""
    dienst, welt = knoten
    welt.volt, dienst.w.stufe = 34.5, HAELT
    dienst.cm = SimpleNamespace(wait_for_service=lambda timeout_sec: False)
    assert dienst.freigeben() == (False, 'controller_manager antwortet nicht')
