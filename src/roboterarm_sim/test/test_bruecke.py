"""Die Brücke zum USB-Board, am nachgebildeten Board. Die letzten Prüfungen brauchen ROS."""
import sys
import threading
import time
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(SRC / 'roboterarm_robstride'), str(SRC / 'roboterarm_sim')]
pytest.importorskip('serial')

from roboterarm_robstride import bruecke as b  # noqa: E402
from roboterarm_robstride import protocol as p  # noqa: E402
from roboterarm_robstride import usb_board  # noqa: E402
from roboterarm_robstride.anschluss import Anschluss, AnschlussFehler  # noqa: E402
from roboterarm_sim.board import Board  # noqa: E402
from roboterarm_sim.motor import FakeMotor  # noqa: E402

RS02, HOST = p.PROFILES['RS02'], 253


class Motor(FakeMotor):
    """Merkt sich, was bei ihm ankam."""

    def __init__(self, nummer=1):
        super().__init__(nummer, RS02)
        self.bekam = []

    def antwort(self, rahmen):
        if rahmen.destination == self.can_id:
            self.bekam.append(rahmen)
        return self.handle(rahmen, 0.0)


def sollwert(motor=1, winkel=0.0):
    return p.make_motion(motor, RS02, winkel, 0.0, 0.0, 0.0, 0.0)


@pytest.fixture
def aufbau(tmp_path, monkeypatch):
    """aufbau(nur_lesen) -> (Brücke, Motor, Board). Die Brücke ist verbunden, ihr Sendefaden läuft."""
    monkeypatch.setattr(b, 'NEU_SUCHEN', 0.05)
    offen, laeuft = [], [True]

    def bauen(nur_lesen=False, motoren=1, **board):
        motoren, meldungen = [Motor(nr + 1) for nr in range(motoren)], []
        brett = Board(*motoren, link=tmp_path / 'board', **board)
        bruecke = b.Bruecke(lambda: Anschluss(str(tmp_path / 'board'), usb_board.BAUD, 0.02),
                            lambda text, gut: meldungen.append((text, gut)), nur_lesen)
        bruecke.meldungen = meldungen

        def weitergeben():
            while laeuft[0]:
                bruecke.weitergeben(0.02)
        faden = threading.Thread(target=weitergeben, daemon=True)
        faden.start()
        offen.append((brett, faden))
        bis(bruecke, lambda: bruecke.zustand()['verbunden'])
        return bruecke, motoren[0] if len(motoren) == 1 else motoren, brett
    yield bauen
    laeuft[0] = False
    for brett, faden in offen:
        faden.join(1.0)
        assert not faden.is_alive()
        brett.close()


def bis(bruecke, fertig, frist=3.0):
    """Empfängt, bis fertig() gilt. Gibt alles Empfangene zurück."""
    rahmen, ende = [], time.monotonic() + frist
    while not fertig():
        assert time.monotonic() < ende, 'es kam nichts'
        rahmen += bruecke.empfangen(0.01)
    return rahmen


def test_frames_pass_both_ways_unchanged(aufbau):
    bruecke, motor, _ = aufbau()
    hin = [p.make_enable(1, HOST), sollwert(winkel=0.5), p.make_read_param(1, HOST, p.PARAM_MECH_POS),
           p.make_write_param(1, HOST, p.PARAM_LIMIT_TORQUE, 3.0)]
    pruefling = Motor()
    erwartet = [a for r in hin for a in pruefling.antwort(r)]
    assert all([bruecke.senden(r) for r in hin])
    assert bis(bruecke, lambda: bruecke.empfangen_ == len(erwartet)) == erwartet and motor.bekam == hin
    assert bruecke.zustand()['gesendet'] == 4 and bruecke.zustand()['verworfen'] == 0


def test_reading_lets_nothing_but_questions_through(aufbau):
    """AGENTS.md: Ein Werkzeug, das nur lesen soll, sendet nie Freigabe, Sollwert oder Schreibbefehl."""
    bruecke, motor, _ = aufbau(nur_lesen=True)
    erlaubt = [art for art in range(32) if bruecke.senden(p.Frame(art << 24 | HOST << 8 | 1, bytes(8)))]
    assert erlaubt == [p.TYPE_GET_ID, p.TYPE_READ_PARAM]
    bis(bruecke, lambda: len(motor.bekam) == 2)
    time.sleep(0.05)
    assert {r.type for r in motor.bekam} == {p.TYPE_GET_ID, p.TYPE_READ_PARAM} and motor.mode == p.MODE_RESET
    bruecke.senden(p.make_enable(1, HOST))
    aufgehalten = [text for text, gut in bruecke.meldungen if not gut]
    assert len(aufgehalten) == 30 and any('enable' in text for text in aufgehalten)     # je Art eine Meldung


def test_reading_is_the_default():
    assert b.Bruecke(None, None).nur_lesen


def test_a_pulled_cable_is_found_again_and_old_set_points_are_gone(aufbau):
    bruecke, motor, brett = aufbau()
    bruecke.senden(p.make_enable(1, HOST))
    bis(bruecke, lambda: motor.mode == p.MODE_RUN)
    brett.kabel = False
    bis(bruecke, lambda: not bruecke.zustand()['verbunden'])
    vorher = len(motor.bekam)
    assert not any([bruecke.senden(sollwert(winkel=1.0)) for _ in range(50)])
    bis(bruecke, lambda: bruecke.anschluss is None)
    assert not bruecke.senden(p.make_enable(1, HOST))
    brett.kabel = True
    bis(bruecke, lambda: bruecke.zustand()['verbunden'])
    assert bruecke.senden(sollwert(winkel=0.2))
    bis(bruecke, lambda: len(motor.bekam) > vorher)
    assert motor.bekam[vorher:] == [sollwert(winkel=0.2)]
    texte = [text for text, _ in bruecke.meldungen]
    assert sum('abgerissen' in t for t in texte) == 1 and sum('Board verbunden' in t for t in texte) == 2


def test_a_missing_board_is_reported_once(monkeypatch):
    monkeypatch.setattr(b, 'NEU_SUCHEN', 0.0)
    meldungen = []

    def fehlt():
        raise AnschlussFehler('RobStride-Board nicht gefunden')
    bruecke = b.Bruecke(fehlt, lambda text, gut: meldungen.append((text, gut)))
    for _ in range(5):
        assert bruecke.empfangen(0.001) == []
    assert meldungen == [('RobStride-Board nicht gefunden', False)]
    assert not bruecke.zustand()['verbunden']


def test_a_plug_that_bounces_is_only_a_failed_try(monkeypatch):
    """Kabel gleich nach dem Öffnen wieder ab: eine Meldung, kein Absturz, und der Anschluss ist zu."""
    import termios

    from roboterarm_robstride import anschluss
    zu = []

    class Wackelt:
        def __init__(self, *_, **__):
            pass

        def reset_input_buffer(self):
            raise termios.error(5, 'Input/output error')

        def close(self):
            zu.append(True)
    monkeypatch.setattr(anschluss.serial, 'Serial', Wackelt)
    with pytest.raises(AnschlussFehler, match='abgerissen'):
        Anschluss('/dev/ttyUSB0', usb_board.BAUD)
    assert zu == [True]


class Mitschrift:
    """Ein Anschluss, der nur mitschreibt."""
    geraet = 'mitschrift'

    def __init__(self, fehler=False):
        self.fehler, self.geschrieben, self.antworten, self.zu = fehler, [], b'', False

    def senden(self, daten):
        if self.fehler:
            raise AnschlussFehler('Die Verbindung ist abgerissen.')
        self.geschrieben.append(usb_board.Unpacker().feed(daten))

    def lesen(self, frist):
        daten, self.antworten = self.antworten, b''
        return daten

    def schliessen(self):
        self.zu = True


def mitschrift(**art):
    anschluss = Mitschrift(**art)
    bruecke = b.Bruecke(lambda: anschluss, lambda *_: None, nur_lesen=False)
    bruecke.empfangen(0)
    return bruecke, anschluss


def test_set_points_never_pile_up():
    """Kommt das Board nicht nach, ersetzt der neue Sollwert den wartenden. Was davor und dahinter gehört, bleibt."""
    bruecke, anschluss = mitschrift()
    for winkel in (0.1, 0.2, 0.3):
        for motor in (1, 2, 3):
            assert bruecke.senden(sollwert(motor, winkel))
    assert bruecke.schlange == [sollwert(1, 0.3), sollwert(2, 0.3), sollwert(3, 0.3)]
    assert bruecke.zustand()['ersetzt'] == 6 and bruecke.zustand()['verworfen'] == 0
    freigabe = p.make_enable(1, HOST)
    bruecke.senden(freigabe)
    bruecke.senden(sollwert(1, 0.4))
    assert bruecke.schlange == [sollwert(1, 0.3), sollwert(2, 0.3), sollwert(3, 0.3), freigabe, sollwert(1, 0.4)]
    for _ in range(100):
        bruecke.senden(p.make_read_param(2, HOST, p.PARAM_MECH_POS))
    assert len(bruecke.schlange) == b.WARTEN_MAX and bruecke.zustand()['verworfen'] == 45


def test_a_stop_overtakes_waiting_set_points():
    bruecke, _ = mitschrift()
    for motor in (1, 2):
        bruecke.senden(sollwert(motor))
    halt = p.make_stop(1, HOST)
    bruecke.senden(halt)
    assert bruecke.schlange == [sollwert(2), halt]


def test_never_more_than_two_and_only_after_both_answers(monkeypatch):
    monkeypatch.setattr(b, 'ANTWORT_FRIST', 1.0)
    bruecke, anschluss = mitschrift()
    for motor in range(1, 6):
        bruecke.senden(sollwert(motor))
    faden = threading.Thread(target=lambda: [bruecke.weitergeben() for _ in range(3)], daemon=True)
    faden.start()

    def antwort(*motoren):
        anschluss.antworten = b''.join(usb_board.pack(p.make_feedback(m, HOST, RS02, p.MODE_RUN, 0, 0.0, 0.0, 0.0, 25.0)) for m in motoren)
        bruecke.empfangen(0)
        time.sleep(0.05)
        return [[r.destination for r in stueck] for stueck in anschluss.geschrieben]
    time.sleep(0.05)
    assert antwort() == [[1, 2]]
    assert antwort(2) == [[1, 2]]                       # einer von beiden genügt nicht
    assert antwort(1) == [[1, 2], [3, 4]]
    assert antwort(3, 4) == [[1, 2], [3, 4], [5]]
    antwort(5)
    faden.join(1.0)
    assert not faden.is_alive() and bruecke.zustand()['ohne_antwort'] == 0


def test_a_silent_motor_does_not_hold_up_the_others():
    bruecke, anschluss = mitschrift()

    def takt():
        for motor in (1, 2, 3):
            bruecke.senden(sollwert(motor))
        anfang = time.monotonic()
        assert bruecke.weitergeben() and bruecke.weitergeben() and not bruecke.weitergeben(0)
        return time.monotonic() - anfang
    assert 2 * b.ANTWORT_FRIST <= takt() < 0.1
    assert 2 * b.STUMM_FRIST <= takt() < b.ANTWORT_FRIST       # jetzt ist bekannt, dass alle schweigen
    assert len(anschluss.geschrieben) == 4 and bruecke.zustand()['ohne_antwort'] == 6
    anschluss.antworten = usb_board.pack(p.make_feedback(3, HOST, RS02, p.MODE_RUN, 0, 0.0, 0.0, 0.0, 25.0))
    bruecke.empfangen(0)                                       # Motor 3 meldet sich wieder
    assert b.STUMM_FRIST + b.ANTWORT_FRIST <= takt() < 0.1


def test_after_a_gap_the_set_points_are_led_there_gently():
    """0,3 s ohne Bus mitten in einer Fahrt mit 0,5 rad/s: Der Bahnregler ist 0,15 rad voraus, der Arm steht."""
    anschluss, uhr = Mitschrift(), [10.0]
    bruecke = b.Bruecke(lambda: anschluss, lambda *_: None, nur_lesen=False, uhr=lambda: uhr[0],
                        uebersetzung={1: 1.0, 2: 5.0})
    bruecke.empfangen(0)

    def takt(gelenk, antwortet=True, betrieb=p.MODE_RUN):
        """Ein Reglertakt für beide Motoren. Liefert die Winkel am Gelenk, die zum Board gingen."""
        uhr[0] += 0.01
        for motor, mal in ((1, 1.0), (2, 5.0)):
            bruecke.senden(p.make_motion(motor, RS02, gelenk * mal, 0.0, 0.0, 150.0, 2.0))
        jetzt, bruecke.schlange = [bruecke._heranfuehren(r) for r in bruecke.schlange], []
        if antwortet:
            bruecke.offen = [1, 2]
            anschluss.antworten = b''.join(usb_board.pack(p.make_feedback(m, HOST, RS02, betrieb, 0, 0, 0, 0, 25.0))
                                           for m in (1, 2))
            bruecke.empfangen(0)
        return [p.decode_motion(r, RS02).position / mal for r, mal in zip(jetzt, (1.0, 5.0))]
    q = 0.0
    for _ in range(50):                                         # im Betrieb ändert die Brücke nichts
        q += 0.005
        assert takt(q) == pytest.approx([q, q], abs=3e-4)
    assert bruecke.gebremst == 0
    stand = q
    for _ in range(30):
        q += 0.005
        takt(q, antwortet=False)
    weg = [takt(q := q + 0.005) for _ in range(80)]
    assert weg[0] == pytest.approx([stand + b.TEMPO * b.LUECKE] * 2, abs=1e-3)
    for davor, danach in zip(weg, weg[1:]):
        assert all(0.0 < d - v <= b.TEMPO * 0.01 + 1e-3 for v, d in zip(davor, danach))
    assert weg[-1] == pytest.approx([q, q], abs=3e-4) and bruecke.gebremst > 40, 'und holt ihn ein'
    takt(q, betrieb=p.MODE_RESET)                               # aus: Danach zählt der alte Sollwert nicht mehr
    assert takt(0.0) == pytest.approx([0.0, 0.0], abs=3e-4)


@pytest.mark.parametrize('dazwischen', [p.make_enable(1, HOST), p.make_stop(1, HOST),
                                        p.make_motion(1, RS02, 0.0, 0.0, 0.0, 0.0, 2.0)])
def test_after_a_power_loss_the_arm_is_not_led_back_to_where_it_was(dazwischen):
    """Der Strom fällt bei gehobenem Arm aus, niemand antwortet. Danach hängt der Arm und wird neu freigegeben."""
    anschluss, uhr = Mitschrift(), [10.0]
    bruecke = b.Bruecke(lambda: anschluss, lambda *_: None, nur_lesen=False, uhr=lambda: uhr[0], uebersetzung={1: 1.0})
    bruecke.empfangen(0)

    def senden(rahmen, antwortet=True):
        uhr[0] += 0.01
        raus = bruecke._heranfuehren(rahmen)
        if antwortet:
            bruecke.offen = [1]
            anschluss.antworten = usb_board.pack(p.make_feedback(1, HOST, RS02, p.MODE_RUN, 0, 0, 0, 0, 25.0))
            bruecke.empfangen(0)
        return raus

    def ziel(winkel):
        return p.make_motion(1, RS02, winkel, 0.0, 0.0, 150.0, 2.0)
    senden(ziel(1.5))
    for _ in range(100):
        senden(ziel(1.5), antwortet=False)
    assert senden(dazwischen) is dazwischen
    assert senden(ziel(0.0)) == ziel(0.0), 'der erste Sollwert gilt so, wie er kommt'


def test_a_blocked_board_is_dropped_and_opened_again():
    anschluesse = [Mitschrift(fehler=True), Mitschrift()]
    vorrat = list(anschluesse)
    bruecke = b.Bruecke(lambda: vorrat.pop(0), lambda *_: None, nur_lesen=False)
    bruecke.empfangen(0)
    for motor in (1, 2, 3):
        bruecke.senden(sollwert(motor))
    bruecke.weitergeben()
    assert not bruecke.zustand()['verbunden'] and bruecke.schlange == []
    anschluesse[0].fehler = False
    assert not bruecke.senden(p.make_stop(1, HOST)) and anschluesse[0].geschrieben == []     # nichts hinterher
    bruecke.naechster_versuch = 0
    bruecke.empfangen(0)
    assert anschluesse[0].zu and bruecke.zustand()['verbunden'] and bruecke.senden(sollwert())


def test_an_objection_stops_everything_to_the_motors(aufbau):
    bruecke, motor, _ = aufbau()
    bruecke.sperren('Noch ein Programm schreibt an den Bus')
    assert not bruecke.senden(p.make_enable(1, HOST)) and not bruecke.senden(sollwert())
    bruecke.sperren(None)
    assert bruecke.senden(p.make_enable(1, HOST))
    bis(bruecke, lambda: motor.mode == p.MODE_RUN)
    assert len(motor.bekam) == 1


def test_an_objection_also_stops_what_is_waiting():
    bruecke, _ = mitschrift()
    bruecke.senden(p.make_enable(1, HOST))
    bruecke.sperren('Noch ein Programm schreibt an den Bus')
    assert not bruecke.weitergeben(0)


# ---- das echte Board, gemessen am 24.12.2026 --------------------------------------------------------------------------

def test_the_simulated_board_loses_exactly_what_the_real_one_lost(tmp_path):
    """Zwei Fragen an den Motor, dazwischen 0 bis 5 an leere Nummern. Am RS02 je 200 Paare: bei einer dazwischen ging
    abwechselnd die erste und die zweite verloren, bei zweien immer die zweite, sonst keine."""
    motor = Motor()
    brett = Board(motor, gebremst=True, halbduplex=True, link=tmp_path / 'board')
    anschluss = Anschluss(brett.pfad, usb_board.BAUD)
    try:
        gemessen = []
        for dazwischen in range(6):
            bekam = []
            for _ in range(10):
                vorher = len(motor.bekam)
                paar = [p.make_read_param(1, HOST, p.PARAM_MECH_POS), p.make_read_param(1, HOST, p.PARAM_MECH_VEL)]
                leere = [p.make_read_param(100 + i, HOST, p.PARAM_MECH_POS) for i in range(dazwischen)]
                anschluss.senden(b''.join(usb_board.pack(r) for r in [paar[0], *leere, paar[1]]))
                time.sleep(0.01)
                bekam.append([r in motor.bekam[vorher:] for r in paar])
            gemessen.append((bekam.count([True, True]), bekam.count([True, False]), bekam.count([False, True])))
        assert gemessen == [(10, 0, 0), (0, 5, 5), (0, 10, 0), (10, 0, 0), (10, 0, 0), (10, 0, 0)]
    finally:
        anschluss.schliessen()
        brett.close()


def test_six_set_points_at_once_would_fail(tmp_path):
    """So hätte der Treiber ohne die Brücke gesendet: Mehrere Motoren bekommen nichts, und das Board setzt aus zwei
    Sollwerten einen falschen zusammen."""
    motoren = [Motor(nr) for nr in range(1, 7)]
    soll = {nr: p.make_motion(nr, RS02, 0.1 * nr, 0.0, 10.0 * nr, 0.2 * nr, 0.0) for nr in range(1, 7)}
    brett = Board(*motoren, gebremst=True, halbduplex=True, link=tmp_path / 'board')
    anschluss = Anschluss(brett.pfad, usb_board.BAUD)
    try:
        for _ in range(20):
            anschluss.senden(b''.join(usb_board.pack(rahmen) for rahmen in soll.values()))
            time.sleep(0.01)
        richtig = {m.can_id: m.bekam.count(soll[m.can_id]) for m in motoren}
        falsch = {m.can_id: len(m.bekam) - richtig[m.can_id] for m in motoren}
        assert sum(n <= 1 for n in richtig.values()) >= 3 and sum(falsch.values()) >= 15, (richtig, falsch)
        assert brett.vermischt >= 15
    finally:
        anschluss.schliessen()
        brett.close()


def test_the_bridge_reaches_all_six_motors_on_the_real_board(aufbau):
    bruecke, motoren, brett = aufbau(motoren=6, gebremst=True, halbduplex=True)
    for takt in range(50):
        for motor in range(1, 7):
            assert bruecke.senden(sollwert(motor, winkel=0.001 * takt))
        bis(bruecke, lambda: all(len(m.bekam) == takt + 1 for m in motoren))
    assert brett.zerstoert == brett.vermischt == 0
    zustand = bruecke.zustand()
    assert (zustand['gesendet'], zustand['ersetzt'], zustand['ohne_antwort']) == (300, 0, 0)
    assert 0.3 < zustand['antwort_ms']['median'] < b.ANTWORT_FRIST * 1000


def test_sending_survives_a_cable_that_comes_and_goes(aufbau):
    """Der Treiber sendet weiter, während der andere Faden den Anschluss schließt und neu öffnet."""
    bruecke, motor, brett = aufbau()
    fehler, laeuft = [], [True]

    def treiber():
        try:
            while laeuft[0]:
                bruecke.senden(sollwert())
        except Exception as e:                          # genau das darf nicht vorkommen
            fehler.append(e)
    faden = threading.Thread(target=treiber)
    faden.start()
    try:
        for _ in range(4):
            brett.kabel = False
            bis(bruecke, lambda: bruecke.anschluss is None)
            brett.kabel = True
            bis(bruecke, lambda: bruecke.zustand()['verbunden'])
    finally:
        laeuft[0] = False
        faden.join(2.0)
    assert not fehler and not faden.is_alive()


# ---- mit ROS -------------------------------------------------------------------------------------------------------

@pytest.fixture
def knoten(aufbau, tmp_path):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('can_msgs')
    from rclpy.parameter import Parameter
    from roboterarm_robstride import bruecke_node as bn
    motor = Motor()
    brett = Board(motor, link=tmp_path / 'ros_board')
    kontext = rclpy.context.Context()
    rclpy.init(context=kontext)
    fremde = []

    def bauen(nur_lesen):
        node = bn.BrueckeNode([Parameter('geraet', value=str(tmp_path / 'ros_board')),
                               Parameter('nur_lesen', value=nur_lesen)], context=kontext)
        fremde.append(node)

        def sender(name, thema):
            from can_msgs.msg import Frame as CanFrame
            fremd = rclpy.create_node(name, context=kontext)
            fremde.append(fremd)
            fremd.create_publisher(CanFrame, thema, 1)
            return fremd

        def warte(fertig, frist=5.0):
            ende = time.monotonic() + frist
            while time.monotonic() < ende:
                node.on_timer()
                node.bruecke.weitergeben(0)
                node.bruecke.empfangen(0.01)
                if fertig():
                    return True
            return False
        return node, motor, sender, warte
    yield bauen
    for node in fremde:
        node.destroy_node()
    rclpy.shutdown(context=kontext)
    brett.close()


def test_the_node_reads_only_unless_told_otherwise():
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('can_msgs')
    from roboterarm_robstride import bruecke_node as bn
    kontext = rclpy.context.Context()
    rclpy.init(context=kontext)
    node = bn.BrueckeNode(context=kontext)
    try:
        assert node.bruecke.nur_lesen
    finally:
        node.destroy_node()
        rclpy.shutdown(context=kontext)


def test_a_simulation_next_door_never_reaches_the_motors(knoten):
    """Die Attrappe antwortet auf from_can_bus: Läuft sie nebenher, geht nichts zu den echten Motoren."""
    node, motor, sender, warte = knoten(nur_lesen=False)
    assert warte(lambda: node.bruecke.zustand()['verbunden'])
    from roboterarm_robstride.can_topics import to_msg
    fremd = sender('roboterarm_attrappe', 'from_can_bus')
    assert warte(lambda: node.bruecke.einwand)
    assert 'roboterarm_attrappe' in node.bruecke.einwand and 'Simulation' in node.bruecke.einwand
    node.on_frame(to_msg(p.make_enable(1, HOST)))
    fremd.destroy_node()
    assert warte(lambda: not node.bruecke.einwand)
    assert motor.bekam == []
    node.on_frame(to_msg(p.make_enable(1, HOST)))
    assert warte(lambda: motor.mode == p.MODE_RUN)


@pytest.mark.parametrize('nur_lesen, namen, einwand', [
    (False, ['arm_waechter', 'arm_waechter_weiterleitung'], False),         # der Wächter, wie er sein soll
    (False, ['arm_waechter', 'arm_waechter_weiterleitung', 'arm_waechter'], True),      # ein zweiter Wächter
    (False, ['treiber_am_waechter_vorbei'], True),
    (True, ['roboterarm_lesen'], False)])                                   # Lesewerkzeug, die Brücke lässt nur Fragen durch
def test_only_the_guard_may_write_to_the_motors(knoten, nur_lesen, namen, einwand):
    node, _, sender, warte = knoten(nur_lesen)
    for name in namen:
        sender(name, 'to_can_bus')
    assert warte(lambda: len(node.get_publishers_info_by_topic('to_can_bus')) == len(namen))
    assert warte(lambda: bool(node.bruecke.einwand) == einwand)
    time.sleep(0.3)
    node.on_timer()
    assert bool(node.bruecke.einwand) == einwand, node.bruecke.einwand


@pytest.mark.parametrize('laufen, heimnetz, einwand', [
    (1, 'zu', False),           # der alte ist abgestürzt, DDS hat es nur noch nicht gemerkt
    (2, 'zu', True),            # zwei Wächter
    (0, 'zu', True),            # wer da schreibt, lässt sich nicht feststellen
    (1, 'offen', True),         # der zweite könnte auf einem anderen Rechner laufen
])
def test_a_restarted_guard_may_write_at_once(knoten, monkeypatch, laufen, heimnetz, einwand):
    from roboterarm_robstride import netz
    node, _, sender, warte = knoten(nur_lesen=False)
    monkeypatch.setattr(netz, 'laufen', lambda programm, domaene: laufen)
    monkeypatch.setenv(netz.SCHALTER, heimnetz)
    for name in ['arm_waechter', 'arm_waechter_weiterleitung'] * 2:
        sender(name, 'to_can_bus')
    assert warte(lambda: len(node.get_publishers_info_by_topic('to_can_bus')) == 4)
    node.on_timer()
    assert bool(node.bruecke.einwand) == einwand, node.bruecke.einwand
    if not einwand:
        sender('fremdes_programm', 'to_can_bus')
        assert warte(lambda: node.bruecke.einwand)
        assert 'fremdes_programm' in node.bruecke.einwand and 'arm_waechter' not in node.bruecke.einwand
