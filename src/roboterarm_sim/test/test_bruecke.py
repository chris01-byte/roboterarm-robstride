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
    """aufbau(nur_lesen) -> (Brücke, Motor, Board). Die Brücke ist verbunden."""
    monkeypatch.setattr(b, 'NEU_SUCHEN', 0.05)
    offen = []

    def bauen(nur_lesen=False, **board):
        motor, meldungen = Motor(), []
        brett = Board(motor, link=tmp_path / 'board', **board)
        offen.append(brett)
        bruecke = b.Bruecke(lambda: Anschluss(str(tmp_path / 'board'), usb_board.BAUD, 0.02),
                            lambda text, gut: meldungen.append((text, gut)), nur_lesen)
        bruecke.meldungen = meldungen
        bis(bruecke, lambda: bruecke.zustand()['verbunden'])
        return bruecke, motor, brett
    yield bauen
    for brett in offen:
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
           p.make_write_param(1, HOST, p.PARAM_LIMIT_TORQUE, 3.0), p.make_stop(1, HOST)]
    pruefling = Motor()
    erwartet = [a for r in hin for a in pruefling.antwort(r)]
    assert all([bruecke.senden(r) for r in hin])
    assert bis(bruecke, lambda: bruecke.empfangen_ == len(erwartet)) == erwartet and motor.bekam == hin
    assert bruecke.zustand()['gesendet'] == 5 and bruecke.zustand()['verworfen'] == 0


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


class ZaeherAnschluss:
    """Ein Board, das nicht nachkommt."""
    geraet = 'zaeh'

    def __init__(self, wartet=0, fehler=False):
        self.stau, self.fehler, self.geschrieben, self.zu = wartet, fehler, [], False

    def wartet(self):
        return self.stau

    def senden(self, daten):
        if self.fehler:
            raise AnschlussFehler('Die Verbindung ist abgerissen.')
        self.geschrieben.append(daten)

    def lesen(self, frist):
        return b''

    def schliessen(self):
        self.zu = True


def test_set_points_never_pile_up():
    """Kommt das Board nicht nach, fallen Sollwerte weg, statt sich zu verspäten. Alles andere geht noch durch."""
    zaeh = ZaeherAnschluss(wartet=b.STAU + 1)
    bruecke = b.Bruecke(lambda: zaeh, lambda *_: None, nur_lesen=False)
    bruecke.empfangen(0)
    assert not bruecke.senden(sollwert()) and bruecke.senden(p.make_stop(1, HOST))
    zaeh.stau = b.STAU
    assert bruecke.senden(sollwert())
    assert bruecke.zustand()['verworfen'] == 1 and len(zaeh.geschrieben) == 2


def test_a_blocked_board_is_dropped_and_opened_again():
    boards = [ZaeherAnschluss(fehler=True), ZaeherAnschluss()]
    vorrat = list(boards)
    bruecke = b.Bruecke(lambda: vorrat.pop(0), lambda *_: None, nur_lesen=False)
    bruecke.empfangen(0)
    assert not bruecke.senden(sollwert()) and not bruecke.zustand()['verbunden']
    boards[0].fehler = False
    assert not bruecke.senden(p.make_stop(1, HOST)) and boards[0].geschrieben == []     # nichts hinterher
    bruecke.naechster_versuch = 0
    bruecke.empfangen(0)
    assert boards[0].zu and bruecke.zustand()['verbunden'] and bruecke.senden(sollwert())


def test_an_objection_stops_everything_to_the_motors(aufbau):
    bruecke, motor, _ = aufbau()
    bruecke.einwand = 'Noch ein Programm schreibt an den Bus'
    assert not bruecke.senden(p.make_enable(1, HOST)) and not bruecke.senden(sollwert())
    bruecke.einwand = None
    assert bruecke.senden(p.make_enable(1, HOST))
    bis(bruecke, lambda: motor.mode == p.MODE_RUN)
    assert len(motor.bekam) == 1


def test_answer_time_and_missing_answers_are_counted(aufbau):
    bruecke, motor, _ = aufbau(gebremst=True)
    bruecke.senden(p.make_enable(1, HOST))
    bis(bruecke, lambda: motor.mode == p.MODE_RUN)
    for _ in range(20):
        bruecke.senden(sollwert())
        bis(bruecke, lambda: not bruecke.unterwegs)
    zustand = bruecke.zustand()
    assert zustand['unbeantwortet'] == 0 and 0.3 < zustand['antwort_ms']['median'] < 20
    bruecke.senden(sollwert(motor=5))                   # den gibt es nicht
    bruecke.senden(sollwert(motor=5))
    assert bruecke.zustand()['unbeantwortet'] == 1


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
