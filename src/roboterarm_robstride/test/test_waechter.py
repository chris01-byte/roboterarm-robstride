"""Prüft den Wächter für Freigabebefehle (A4) ohne ROS."""
import math
from types import SimpleNamespace

import pytest
import yaml

from roboterarm_robstride import joints
from roboterarm_robstride import protocol as p
from roboterarm_robstride.waechter import (AKKU, AUS, FEHLER, FREI, GEREGELT, HAELT, HITZE, PAUSE, PERSON, SENKT, STROM, Waechter,
                                           momentgrenzen_rahmen, ohne_strom, ueberwachung_rahmen, unbestaetigt, winkel_einwand)

CFG = joints.load()
HOST = 253
MOTOREN = (1, 2, 3, 4, 5, 6)
RS02 = p.PROFILES['RS02']


class Uhr:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def uhr():
    return Uhr()


@pytest.fixture
def w(uhr):
    return Waechter(CFG, clock=uhr, fenster_max_s=15.0, stopp_pause_s=0.1)


def geregelt(w):
    """Von einer Person freigegeben, der Bahnregler läuft."""
    w.oeffnen()
    for m in MOTOREN:
        w.weiter(p.make_enable(m, HOST))
    w.schliessen()
    w.regler_laeuft()
    for m in MOTOREN:
        assert len(w.weiter(ziel(m, 0.1))) == 1
    assert w.stufe == GEREGELT
    return w


def test_while_nothing_holds_everything_but_enable_and_force_passes(w):
    frames = [p.make_stop(3, HOST), p.make_stop(3, HOST, clear_fault=True), p.make_read_param(2, HOST, 0x7019),
              p.make_write_param(2, HOST, p.PARAM_RUN_MODE, 0), p.make_set_zero(5, HOST), p.make_get_id(1, HOST),
              p.make_motion(1, p.PROFILES['RS02'], 0.1, 0.0, 0.0, 0.0, 1.0)]
    for f in frames:
        assert w.weiter(f) == [f]
    kraft = p.decode_motion(w.weiter(ziel(1, 1.0))[0], RS02)
    assert kraft.kp == 0.0 and w.weiter(ziel(9, 1.0)) == [], 'Motor 9 gibt es nicht'
    z = w.zustand()
    assert z['zustand'] == AUS and z['aufgehalten'] == 0 and z['gesperrt'] == 0 and z['ohne_moment'] == 1
    assert w.takt() == [], 'von sich aus schickt er nichts'


@pytest.mark.parametrize('stufe', [AUS, GEREGELT])
def test_the_watchdog_of_the_driver_is_answered_and_never_passed_on(w, stufe):
    frage = p.make_read_param(2, HOST, p.PARAM_CAN_TIMEOUT)
    assert w.antwort(frage) is None and w.weiter(frage) == [frage], 'ohne Vorgabe des Treibers antwortet der Motor'
    if stufe == GEREGELT:
        geregelt(w)
    schreiben, frage = ueberwachung_rahmen([2], HOST, 4000)
    assert w.weiter(schreiben) == [] and w.weiter(frage) == []
    assert p.decode_param_reply(w.antwort(frage)) == (2, HOST, p.PARAM_CAN_TIMEOUT, 4000)
    andere = p.make_read_param(2, HOST, p.PARAM_MECH_POS)
    assert w.antwort(andere) is None and w.weiter(andere) == [andere]
    assert [p.param_unpack(p.PARAM_CAN_TIMEOUT, f.data[4:8]) for f in ueberwachung_rahmen(MOTOREN, HOST)[::2]] == [0] * 6


def test_a_new_enable_never_reaches_a_motor_that_holds(w):
    """Auch nicht, wenn eine Person neu freigibt: Der Motor vergäße kurz seinen Sollwert."""
    geregelt(w).halten('Test')
    w.oeffnen()
    assert w.weiter(p.make_enable(2, HOST)) == [] and w.durchgelassen == 6 and not w.sperren


def test_an_enable_outside_the_window_makes_the_guard_hold(w):
    geregelt(w)
    assert w.weiter(p.make_enable(4, HOST)) == []
    assert w.stufe == HAELT and 'arm_j4' in w.grund and w.zustand()['letzte_sperre_motor'] == 4
    gehalten = w.takt()
    assert [f.destination for f in gehalten] == list(MOTOREN) and all(p.holds_position(f) for f in gehalten)


@pytest.mark.parametrize('stufe', [GEREGELT, PAUSE, HAELT])
def test_a_target_without_position_gain_never_reaches_a_motor_that_holds(w, stufe):
    """So nimmt der Treiber den Motoren die Kraft, noch vor dem Halt."""
    geregelt(w)
    if stufe == PAUSE:
        w._pausieren('Test')
    if stufe == HAELT:
        w.halten('Test')
    for m in MOTOREN:
        assert w.weiter(ziel(m, 0.0, kp=0.0)) == [] and w.weiter(ziel(m, 0.0, kp=0.0, kd=0.0)) == []
    assert w.stufe == (HAELT if stufe == HAELT else PAUSE) and len(w.takt()) == 6


def test_missing_targets_are_a_pause_that_heals_by_itself(w, uhr):
    geregelt(w)
    uhr.t += 0.4
    assert w.takt() == [] and w.stufe == GEREGELT
    uhr.t += 0.2
    assert len(w.takt()) == 6 and w.stufe == PAUSE
    neu = ziel(1, 0.2)
    assert w.weiter(neu) == [neu] and w.stufe == GEREGELT and w.grund is None


@pytest.mark.parametrize('ursache', [PERSON, AKKU, HITZE])
def test_it_still_knows_why_it_lowered_the_arm_once_the_motors_are_off(w, ursache):
    """Ein Programm soll den Satz für die Person nicht durchsuchen müssen. Mit der nächsten Freigabe ist es vorbei."""
    geregelt(w).soll = {m: ziel(m, 0.1) for m in MOTOREN}
    assert w.zustand()['ursache'] is None and w.senken('Test', ursache)
    assert (w.zustand()['zustand'], w.zustand()['ursache']) == (SENKT, ursache)
    w._aus('Abgesenkt. Test')
    assert (w.zustand()['zustand'], w.zustand()['ursache']) == (AUS, ursache)
    w.oeffnen()
    assert w.stufe == FREI and w.zustand()['ursache'] is None


def test_a_fault_and_a_power_failure_are_causes_too(w):
    geregelt(w).halten('Test')
    assert w.zustand()['ursache'] == FEHLER
    for m in MOTOREN:
        w.rueckmeldung(p.make_feedback(m, HOST, CFG.by_can_id(m).profile, p.MODE_RESET, 0, 0, 0, 0, 30))
    w.pruefen()
    assert (w.stufe, w.zustand()['ursache']) == (AUS, STROM)


def test_old_temperatures_do_not_count_after_a_release(w):
    w.temperatur[3] = 120.0
    geregelt(w).pruefen()
    assert w.stufe == GEREGELT
    w.temperatur[3] = CFG.hot - 0.1
    w.pruefen()
    assert w.stufe == GEREGELT and list(w.zustand()['zu_warm']) == ['arm_j3']


def test_enable_passes_only_while_a_person_releases(w):
    w.oeffnen()
    for m in MOTOREN:
        assert w.weiter(p.make_enable(m, HOST)) == [p.make_enable(m, HOST)]
    w.schliessen()
    assert w.durchgelassen == 6 and not w.sperren


def test_an_enable_outside_the_window_never_reaches_the_motor_and_stops_all(w):
    out = w.weiter(p.make_enable(4, HOST))
    assert p.make_enable(4, HOST) not in out
    assert [f.type for f in out] == [p.TYPE_STOP] * 6
    assert sorted(f.destination for f in out) == list(MOTOREN)
    assert all(f.area & 0xFF == HOST for f in out), 'die Motoren antworten dem Treiber'
    assert all(f.data[0] == 0 for f in out), 'Halt ohne Fehler zu löschen'
    assert w.zustand()['gesperrt'] == 1 and w.zustand()['letzte_sperre_motor'] == 4


def test_the_drivers_retries_are_all_blocked_and_stops_are_not_flooded(w, uhr):
    first = w.weiter(p.make_enable(2, HOST))
    uhr.t += 0.03
    again = w.weiter(p.make_enable(2, HOST))                 # der Treiber versucht es nach 30 ms erneut
    uhr.t += 0.03
    other = w.weiter(p.make_enable(5, HOST))
    uhr.t += 0.2
    later = w.weiter(p.make_enable(2, HOST))
    assert len(first) == 6 and again == [] and other == [] and len(later) == 6
    assert len(w.sperren) == 4 and w.durchgelassen == 0


def test_the_window_closes_by_itself(w, uhr):
    w.oeffnen()
    uhr.t += 14.9
    assert w.fenster_offen
    uhr.t += 0.2
    assert not w.fenster_offen
    assert p.make_enable(1, HOST) not in w.weiter(p.make_enable(1, HOST))


def test_closing_ends_the_window_at_once(w):
    w.oeffnen()
    w.schliessen()
    assert not w.fenster_offen
    assert len(w.weiter(p.make_enable(6, HOST))) == 6


def test_a_wachter_needs_motors():
    with pytest.raises(ValueError):
        Waechter(SimpleNamespace(joints=()))


# ---- Momentgrenze ---------------------------------------------------------------------------

def test_torque_limit_is_written_and_read_back_for_every_motor():
    out = momentgrenzen_rahmen({2: 4.0, 1: 3.0}, HOST)
    assert [(f.type, f.destination) for f in out] == [(p.TYPE_WRITE_PARAM, 1), (p.TYPE_READ_PARAM, 1),
                                                      (p.TYPE_WRITE_PARAM, 2), (p.TYPE_READ_PARAM, 2)]
    assert all(f.area & 0xFF == HOST for f in out), 'mit der Absendernummer des Treibers'
    assert all(int.from_bytes(f.data[:2], 'little') == p.PARAM_LIMIT_TORQUE for f in out)
    assert p.param_unpack(p.PARAM_LIMIT_TORQUE, out[2].data[4:8]) == pytest.approx(4.0)
    assert not any(f.type == p.TYPE_ENABLE for f in out)


def test_a_missing_or_different_answer_is_not_confirmed():
    grenzen = {1: 3.0, 2: 4.0, 3: 6.0}
    assert unbestaetigt(grenzen, {1: 3.0, 2: 4.0, 3: 6.0}) == []
    assert unbestaetigt(grenzen, {1: 3.0, 2: 17.0}) == [2, 3]
    assert unbestaetigt(grenzen, {}) == [1, 2, 3]


# ---- Winkel vor der Freigabe ----------------------------------------------------------------

def winkel(*grad):
    return {j.can_id: math.radians(g) for j, g in zip(CFG.joints, grad)}


def einwand(*grad, stromlos=MOTOREN, davor=None):
    return winkel_einwand(CFG.joints, winkel(*grad), set(stromlos), davor and winkel(*davor))


def test_a_freely_hanging_arm_is_believed():
    assert einwand(0, 0, 0, 0, 0, 0) is None
    assert einwand(-100, 6.9, 150, -7.0, 200, -19) is None, 'J1, J3, J5 und J6 zieht die Schwerkraft nicht auf null'


@pytest.mark.parametrize('j2', [70.5, -73.5])
def test_j2_one_motor_turn_off_is_refused(j2):
    text = einwand(8, j2, 28.6, 1.2, 87.4, 4.9)
    assert 'arm_j2' in text and 'vermutlich bei -1,5°' in text and 'Motorstrom aus- und wieder einschalten' in text


def test_a_direct_joint_one_turn_off_is_refused_even_without_power_loss():
    text = einwand(0, 0, 0, 358.8, 0, 0, stromlos=())
    assert 'arm_j4' in text and '-1,2°' in text and 'arm_j2' not in text


@pytest.mark.parametrize('j2, j4', [(40, 62), (0, 62), (40, 0), (-20, 0)])
def test_after_power_loss_the_arm_must_hang(j2, j4):
    assert 'hängt nicht frei' in einwand(0, j2, 0, j4, 0, 0)


def test_with_power_since_the_last_release_the_arm_may_lie_anywhere():
    assert einwand(0, 71.5, 0, 62, 0, 0, stromlos=()) is None
    assert einwand(0, 71.5, 0, 62, 0, 0, stromlos=(4, 5)) is None, 'J2 kennt seine Umdrehungen noch'


def test_a_joint_behind_its_limit_is_refused():
    assert 'arm_j3 meldet -35,0°, erlaubt sind -33,0° bis 153,0°. Von Hand' in einwand(0, 0, -35, 0, 0, 0)


def test_a_swinging_arm_is_refused():
    assert 'bewegt sich noch' in einwand(0, 2, 0, 1, 0, 0, davor=(0, 7, 0, 1, 0, 0))
    assert einwand(0, 2, 0, 1, 0, 0, davor=(0, 2.5, 0, 1, 40, 0)) is None


def test_a_power_loss_shows_in_the_torque_limit():
    grenzen = {j.can_id: j.limit_torque for j in CFG.joints}
    assert ohne_strom(CFG.joints, grenzen) == set()
    assert ohne_strom(CFG.joints, {**grenzen, 2: RS02.torque}) == {2}
    assert ohne_strom(CFG.joints, {}) == set(MOTOREN)


@pytest.mark.parametrize('joint, change', [('arm_j2', {'hang_tol_deg': None}), ('arm_j2', {'hang_tol_deg': 40.0}),
                                           ('arm_j5', {'position_offset': 0.0})])
def test_a_motor_whose_angle_stays_ambiguous_is_refused_in_the_config(joint, change, tmp_path):
    raw = yaml.safe_load(joints.default_path().read_text(encoding='utf-8'))
    raw['joints'][joint].update(change)
    raw['joints'][joint] = {k: v for k, v in raw['joints'][joint].items() if v is not None}
    path = tmp_path / 'motoren.yaml'
    path.write_text(yaml.safe_dump(raw), encoding='utf-8')
    with pytest.raises(ValueError, match=joint):
        joints.load(path)


# ---- Ohne Moment, bis der Bahnregler läuft -------------------------------------------------------


@pytest.fixture
def sperre(w):
    return w


def ziel(motor, winkel, kp=150.0, kd=2.0):
    return p.make_motion(motor, RS02, winkel, 0.0, 0.0, kp, kd)


def test_after_a_release_targets_go_on_without_torque_until_the_controller_runs(sperre):
    """Wie nach einem Busaussetzer: Der Treiber schickt nach der neuen Freigabe noch den alten Sollwinkel 1,57."""
    f = ziel(4, 1.57)
    sperre.oeffnen()
    assert sperre.stufe == FREI
    out = sperre.weiter(f)
    assert len(out) == 1 and out[0].destination == 4 and out[0].type == p.TYPE_MOTION
    m = p.decode_motion(out[0], RS02)
    assert m.kp == 0.0 and m.velocity == pytest.approx(0.0, abs=2e-3) and m.torque == pytest.approx(0.0, abs=1e-3)
    assert m.kd == pytest.approx(2.0, abs=1e-3), 'die Dämpfung bleibt'
    sperre.schliessen()
    assert p.decode_motion(sperre.weiter(f)[0], RS02).kp == 0.0, 'auch nach dem Fenster, bis der Bahnregler läuft'
    sperre.regler_laeuft()
    assert sperre.weiter(f) == [f]
    z = sperre.zustand()
    assert z['ohne_moment'] == 2 and z['ohne_moment_bis_regler'] is False


def test_targets_without_position_gain_pass_unchanged(sperre):
    sperre.oeffnen()
    neutral = ziel(1, 0.0, kp=0.0)                     # so schickt der Treiber ohne Bahnregler
    assert sperre.weiter(neutral) == [neutral] and sperre.ohne_moment == 0


def test_every_release_starts_without_torque_again(sperre):
    geregelt(sperre)._aus('Der Strom war weg.')
    sperre.oeffnen()                                   # nach einem Fehler gibt eine Person neu frei
    assert p.decode_motion(sperre.weiter(ziel(2, 0.3))[0], RS02).kp == 0.0


def test_the_controller_counts_only_after_a_release(sperre):
    sperre.regler_laeuft()                             # niemand hat freigegeben
    assert p.decode_motion(sperre.weiter(ziel(2, 0.3))[0], RS02).kp == 0.0 and sperre.stufe == AUS
    geregelt(sperre).halten('Test')
    sperre.regler_laeuft()
    assert sperre.weiter(ziel(2, 0.3)) == [] and sperre.stufe == HAELT


def test_the_watchdog_runs_on_the_wall_clock_even_in_lockstep():
    """Eine Startdatei darf ihn nicht auf Simulationszeit stellen, das bremste die Sollwerte (21.12.2026)."""
    rclpy = pytest.importorskip('rclpy')
    import threading
    from roboterarm_robstride import waechter_node as wn
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    try:
        weg = wn.Weiterleitung(Waechter(CFG), threading.Lock())
        dienst = wn.WaechterNode(weg.w, weg.lock, weg, CFG)
        for node in (weg, dienst.lauscher, dienst):
            assert node.get_parameter('use_sim_time').value is False, node.get_name()
        for node in (weg, dienst):
            node.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('erlaubt', [False, True])
@pytest.mark.parametrize('lage, wort', [(['move_group (Prozess 7)'], 'move_group (Prozess 7)'),
                                        (OSError('keine Tabelle'), 'nicht feststellen (keine Tabelle)'), ([], None)])
def test_no_release_while_another_computer_could_reach_the_arm(monkeypatch, erlaubt, lage, wort):
    """Auch wenn es sich nicht feststellen lässt. Nur eine Simulation darf das mit heimnetz_erlaubt übergehen."""
    rclpy = pytest.importorskip('rclpy')
    import threading
    from std_srvs.srv import SetBool
    from roboterarm_robstride import waechter_node as wn

    def erreichbare(domaene):
        if isinstance(lage, OSError):
            raise lage
        return lage
    monkeypatch.setattr(wn.netz, 'erreichbare', erreichbare)
    rclpy.init(args=['--ros-args', '-p', f'heimnetz_erlaubt:={str(erlaubt).lower()}', '-p', 'akku_warnung_v:=0.0', '-p', 'akku_ablegen_v:=0.0'])
    try:
        weg = wn.Weiterleitung(Waechter(CFG), threading.Lock())
        dienst = wn.WaechterNode(weg.w, weg.lock, weg, CFG)
        angefasst = []
        dienst.cm = SimpleNamespace(wait_for_service=lambda timeout_sec: angefasst.append('controller_manager'))
        for freigeben in (True, False):
            angefasst.clear()
            antwort = dienst.on_release(SetBool.Request(data=freigeben), SetBool.Response())
            gesperrt = freigeben and wort is not None and not erlaubt
            assert antwort.success is False and (wort is not None and wort in antwort.message) == gesperrt
            assert angefasst == ([] if gesperrt else ['controller_manager']), 'abschalten geht immer'
            assert freigeben or 'hat nicht bestätigt' in antwort.message, 'hier antwortet kein Motor'
        for node in (weg, dienst):
            node.destroy_node()
    finally:
        rclpy.shutdown()


def test_a_silent_motor_ends_the_running_trajectories():
    """Sonst meldet der Bahnregler eine kurze Fahrt als gelungen, obwohl der Arm steht."""
    rclpy = pytest.importorskip('rclpy')
    import threading
    import time
    from action_msgs.srv import CancelGoal
    from can_msgs.msg import Frame as CanFrame
    from rclpy.executors import SingleThreadedExecutor
    from roboterarm_robstride import waechter_node as wn
    from roboterarm_robstride.can_topics import to_msg
    rclpy.init()
    try:
        weg = wn.Weiterleitung(Waechter(CFG), threading.Lock())
        dienst = wn.WaechterNode(weg.w, weg.lock, weg, CFG)
        bus = rclpy.create_node('bus')
        senden = bus.create_publisher(CanFrame, 'from_can_bus', 50)
        rufe, gesendet = [], {}                             # gesendet: wann jeder Motor sich zuletzt meldete
        bus.create_service(CancelGoal, 'arm_controller/follow_joint_trajectory/_action/cancel_goal',
                           lambda _, antwort: rufe.append(time.monotonic()) or antwort)
        ex = SingleThreadedExecutor()
        ex.add_node(dienst)
        ex.add_node(bus)

        def laufen(sekunden, ohne=()):
            ende = time.monotonic() + sekunden
            while time.monotonic() < ende:
                for j in CFG.joints:
                    if j.can_id not in ohne:
                        gesendet[j.can_id] = time.monotonic()
                        senden.publish(to_msg(p.make_feedback(j.can_id, HOST, j.profile, p.MODE_RUN, 0, 0, 0, 0, 30),
                                              bus.get_clock().now().to_msg()))
                bis = time.monotonic() + 0.01
                while (rest := bis - time.monotonic()) > 0:
                    ex.spin_once(timeout_sec=rest)
        laufen(1.0)
        weg.w.stufe = GEREGELT
        laufen(1.0)
        assert not rufe and weg.w.zustand()['stumm'] == []
        ab = gesendet[4]                                    # solange der Wächter auf eine Antwort wartet, sendet hier niemand
        laufen(1.2, ohne=(4,))
        assert rufe and 0.4 < rufe[0] - ab < 0.9, [round(r - ab, 2) for r in rufe]
        assert weg.w.zustand()['stumm'] == ['arm_j4']
        laufen(0.5)
        rufe.clear()
        laufen(0.7)
        assert not rufe and weg.w.zustand()['stumm'] == [], 'er antwortet wieder, die nächste Fahrt geht'
        weg.w.soll = {m: ziel(m, 0.1) for m in MOTOREN}     # auch wenn er selbst absenkt: Der Bahnregler weiß davon nichts
        assert weg.w.senken('Test', HITZE)
        laufen(0.5)
        assert rufe, 'sonst meldete er die Fahrt als gelungen, und die Finger gingen auf'
        weg.w.stufe = AUS                                   # ausgeschaltet dürfen sie schweigen
        laufen(0.3, ohne=range(1, 7))                       # der letzte Abbruch von eben kann noch unterwegs sein
        rufe.clear()
        laufen(1.0, ohne=range(1, 7))
        assert not rufe and weg.w.zustand()['stumm'] == []
        for knoten in (dienst, weg, bus):
            knoten.destroy_node()
    finally:
        rclpy.shutdown()
